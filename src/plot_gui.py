import tkinter as tk
from tkinter import ttk, messagebox
import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
import os
import re
import time
import glob

# --- Configuration ---
LOG_DIRECTORY = os.path.join(os.path.dirname(__file__), "..", "log")
FILE_PATTERN = "waveform_submit_data_*.csv"
NUM_CHANNELS = 32
NUM_SUBPLOTS = 6
UPDATE_INTERVAL_MS = 1000
NUM_SAMPLES_PER_ROW = 500
HISTORY_SAMPLES = 10000
N_ROWS_NEEDED = (HISTORY_SAMPLES + NUM_SAMPLES_PER_ROW - 1) // NUM_SAMPLES_PER_ROW
# *** OPTIMIZATION: Limit number of files to load ***
MAX_FILES_TO_LOAD = 1 # Load only the most recent 5 files

# --- Configuration Flag ---
AUTO_SELECT_CHANNELS_1_TO_6 = True # Set to False to disable auto-selection

# --- Global Variables ---
root = None
fig = None
axs = None
canvas = None
channel_comboboxes = []
channel_history = {}
SAMPLE_COL_NAMES = [f'Sample_{i}' for i in range(NUM_SAMPLES_PER_ROW)]


# --- Functions ---

def get_timestamp_from_filename(filename):
    """Extracts the timestamp from the filename using regex."""
    match = re.search(r'waveform_submit_data_(\d+)\.csv$', filename)
    if match:
        try:
            return int(match.group(1))
        except ValueError:
            return None
    return None

# --- read_and_update_history ---
def read_and_update_history():
    """
    Finds relevant CSV files, loads only the most recent MAX_FILES_TO_LOAD,
    and updates the historical data for each channel.
    """
    global channel_history
    start_time = time.time()
    absolute_log_dir = os.path.abspath(LOG_DIRECTORY)

    if not os.path.isdir(absolute_log_dir):
        print(f"Warning: Log directory not found: {absolute_log_dir}")
        return False

    # Find all files matching the pattern
    search_path = os.path.join(absolute_log_dir, FILE_PATTERN)
    csv_files = glob.glob(search_path)

    if not csv_files:
        print(f"Warning: No files matching '{FILE_PATTERN}' found in {absolute_log_dir}")
        return False

    # Sort files based on the timestamp in their name (most recent last)
    try:
        sorted_files = sorted(csv_files, key=lambda f: get_timestamp_from_filename(os.path.basename(f)) or 0)
    except Exception as e:
        print(f"Error sorting files based on timestamp: {e}")
        return False # Cannot reliably determine which are latest

    # *** OPTIMIZATION: Select only the last MAX_FILES_TO_LOAD files ***
    files_to_read = sorted_files[-MAX_FILES_TO_LOAD:]
    if not files_to_read:
        print("Warning: No files selected to read after sorting/slicing.")
        return False

    # Read and concatenate data ONLY from the selected files
    all_data_frames = []
    files_read_count = 0
    for file_path in files_to_read: # Iterate over the smaller list
        try:
            if os.path.getsize(file_path) > 0:
                df_part = pd.read_csv(file_path, header=0, on_bad_lines='skip')
                if not df_part.empty:
                    all_data_frames.append(df_part)
                    files_read_count += 1
                # else: # Less verbose logging
                #    print(f"Info: Skipping empty/header-only file: {os.path.basename(file_path)}")
            # else:
            #     print(f"Info: Skipping zero-byte file: {os.path.basename(file_path)}")
        except pd.errors.EmptyDataError:
            # print(f"Info: Skipping empty file (pandas): {os.path.basename(file_path)}")
            pass # Ignore empty files silently now
        except Exception as e:
            print(f"Error reading file {os.path.basename(file_path)}: {e}")
            # Continue trying other files? Or fail? Let's continue for now.

    if not all_data_frames:
        print(f"Warning: No data loaded from the {len(files_to_read)} most recent file(s) attempted.")
        return False

    # Concatenate the limited data
    try:
        df = pd.concat(all_data_frames, ignore_index=True)
    except Exception as e:
        print(f"Error concatenating DataFrames: {e}")
        return False

    # --- Perform Processing on the Combined DataFrame ---
    # (The rest of the processing logic remains the same as before)
    if df.empty:
        print("Warning: Combined DataFrame is empty after concatenating limited files.")
        return False

    if 'ChannelID' not in df.columns or 'Timestamp' not in df.columns:
         print(f"Error: Combined CSV data missing 'ChannelID' or 'Timestamp'.")
         return False

    try:
        df['ChannelID'] = pd.to_numeric(df['ChannelID'], errors='coerce')
        df.dropna(subset=['ChannelID'], inplace=True)
        df['ChannelID'] = df['ChannelID'].astype(int)
        df['Timestamp_numeric'] = pd.to_numeric(df['Timestamp'], errors='coerce')
        df.dropna(subset=['Timestamp_numeric'], inplace=True)
    except Exception as e:
        print(f"Error converting combined ChannelID/Timestamp to numeric: {e}")
        return False

    if df.empty:
        print("Warning: No valid rows after data type conversion.")
        return False

    available_sample_cols = [col for col in SAMPLE_COL_NAMES if col in df.columns]
    if not available_sample_cols:
        print(f"Error: No columns named 'Sample_...' found in combined data.")
        return False

    # Sort the *combined data from the limited files* by timestamp
    df.sort_values(by='Timestamp_numeric', ascending=True, inplace=True)

    # --- Update History: Apply N_ROWS_NEEDED tail to the limited data ---
    updated_channels = 0
    grouped = df.groupby('ChannelID')
    new_history = {}
    for channel_id, group in grouped:
        # Get the last N rows *from the combined data of the last few files*
        channel_hist_df = group.tail(N_ROWS_NEEDED)
        new_history[channel_id] = channel_hist_df
        updated_channels += 1

    channel_history = new_history
    elapsed = time.time() - start_time
    # Updated log message
    # print(f"History updated from {files_read_count}/{len(files_to_read)} recent file(s) for {updated_channels} channels in {elapsed:.3f} seconds.")
    return True

# --- update_plots function ---
def update_plots():
    """Updates the 6 subplots based on combobox selections and stored history."""
    global channel_history, root

    history_was_updated = read_and_update_history()
    actual_sample_cols = SAMPLE_COL_NAMES

    for i in range(NUM_SUBPLOTS):
        if axs is None or i >= len(axs) or not channel_comboboxes or i >= len(channel_comboboxes):
            print("Error: GUI elements not fully initialized.")
            continue
        ax = axs[i]; combo = channel_comboboxes[i]
        try:
            selected_channel_str = combo.get()
            if not selected_channel_str or selected_channel_str == "Select Channel":
                ax.clear(); ax.set_title(f"Subplot {i+1}: Select Channel")
                ax.set_xlabel("Timestamp"); ax.set_ylabel("Value"); ax.grid(True)
                continue

            selected_channel_display = int(selected_channel_str)
            selected_channel_data_id = selected_channel_display - 1
            ax.clear()
            history_df = channel_history.get(selected_channel_data_id)

            if history_df is not None and not history_df.empty:
                available_cols = history_df.columns
                current_actual_sample_cols = [col for col in SAMPLE_COL_NAMES if col in available_cols]
                if not current_actual_sample_cols:
                     ax.set_title(f"Channel {selected_channel_display}: History Format Issue")
                     ax.set_xlabel("Timestamp"); ax.set_ylabel("Value"); ax.grid(True)
                     continue

                num_samples_in_hist_row = len(current_actual_sample_cols)
                all_x = []; all_y = []; start_ts_overall = None; end_ts_overall = None

                for _, row in history_df.iterrows():
                    base_ts = row['Timestamp_numeric']
                    if pd.isna(base_ts): continue
                    samples = row[current_actual_sample_cols].values.astype(float)
                    x_ts = np.arange(base_ts, base_ts + num_samples_in_hist_row)
                    all_x.extend(x_ts); all_y.extend(samples)
                    if start_ts_overall is None: start_ts_overall = base_ts
                    end_ts_overall = x_ts[-1]

                if all_x:
                    ax.plot(all_x, all_y)
                    title = f"Channel {selected_channel_display}"
                    if start_ts_overall is not None and end_ts_overall is not None:
                         try: title += f" (TS: {int(start_ts_overall)}...{int(end_ts_overall)})"
                         except: title += f" (TS: {start_ts_overall:.1f}...{end_ts_overall:.1f})"
                    ax.set_title(title)
                else: ax.set_title(f"Channel {selected_channel_display}: No Valid History Points")
            else: ax.set_title(f"Channel {selected_channel_display}: No Data / History")
            ax.set_xlabel("Timestamp"); ax.set_ylabel("Value"); ax.grid(True)
        except ValueError:
             ax.clear(); ax.set_title(f"Subplot {i+1}: Invalid Channel")
             ax.set_xlabel("Timestamp"); ax.set_ylabel("Value"); ax.grid(True)
             if combo: print(f"Warning: Invalid channel selection: '{combo.get()}'")
        except Exception as e:
            ax.clear(); title = f"Subplot {i+1}: Plot Error"
            try:
                 if combo: sel_ch_str = combo.get()
                 if sel_ch_str != "Select Channel": title = f"Channel {int(sel_ch_str)}: Plot Error"
            except: pass
            ax.set_title(title)
            ax.set_xlabel("Timestamp"); ax.set_ylabel("Value"); ax.grid(True)
            print(f"Plotting Error (Subplot {i+1}, Sel: {combo.get()}): {e}")
            import traceback; traceback.print_exc()

    if canvas: canvas.draw_idle()
    if root and root.winfo_exists(): root.after(UPDATE_INTERVAL_MS, update_plots)


# --- create_gui function ---
def create_gui():
    """Creates the main Tkinter window and widgets."""
    global root, fig, axs, canvas, channel_comboboxes, AUTO_SELECT_CHANNELS_1_TO_6

    root = tk.Tk()
    root.title(f"Dual-CPU Waveform Visualizer (History: ~{HISTORY_SAMPLES} samples from '{LOG_DIRECTORY}')")

    path_info_frame = ttk.Frame(root, padding="5"); path_info_frame.pack(side=tk.TOP, fill=tk.X)
    intended_path_label = ttk.Label(path_info_frame, text=f"Monitoring Directory: {os.path.abspath(LOG_DIRECTORY)}")
    intended_path_label.pack(anchor=tk.W)

    plot_frame = ttk.Frame(root); plot_frame.pack(side=tk.TOP, fill=tk.BOTH, expand=True)
    fig, axs = plt.subplots(2, 3, figsize=(15, 8)); fig.tight_layout(pad=3.0)
    axs = axs.flatten()
    canvas = FigureCanvasTkAgg(fig, master=plot_frame); canvas_widget = canvas.get_tk_widget()
    canvas_widget.pack(side=tk.TOP, fill=tk.BOTH, expand=True)

    control_frame = ttk.Frame(root, padding="10"); control_frame.pack(side=tk.BOTTOM, fill=tk.X)
    channel_options = ["Select Channel"] + list(range(1, NUM_CHANNELS + 1))
    channel_comboboxes = []
    for i in range(NUM_SUBPLOTS):
        label = ttk.Label(control_frame, text=f"Plot {i+1} Ch:"); label.grid(row=i // 3, column=(i % 3) * 2, padx=(10,2), pady=5, sticky=tk.W)
        combo = ttk.Combobox(control_frame, values=channel_options, state="readonly", width=15); combo.current(0)
        combo.grid(row=i // 3, column=(i % 3) * 2 + 1, padx=(0,10), pady=5, sticky=tk.W)
        channel_comboboxes.append(combo)

        # --- Auto-select channels 1 to 6 if flag is True ---
        if AUTO_SELECT_CHANNELS_1_TO_6 and i < NUM_SUBPLOTS:
            combo.set(channel_options[i + 1])  # Set to Channel 1 to 6

    update_button = ttk.Button(control_frame, text="Update Manually", command=lambda: update_plots())
    update_button.grid(row=2, column=0, columnspan=6, pady=10)

    print("Performing initial history load...")
    read_and_update_history()
    print("Initial load complete. Starting GUI.")
    root.after(100, update_plots)

    def on_closing():
        global root, fig
        print("Closing application...")
        if root: root.after_cancel(root.after_idle(lambda: None)); root.destroy(); root = None
        if fig: plt.close(fig); fig = None; axs = None; canvas = None

    root.protocol("WM_DELETE_WINDOW", on_closing)
    root.mainloop()

# --- __main__ ---
if __name__ == "__main__":
    dependencies_ok = True; missing = []
    try: import pandas as pd
    except ImportError: missing.append("pandas"); dependencies_ok = False
    try: import numpy as np
    except ImportError: missing.append("numpy"); dependencies_ok = False
    try: import matplotlib.pyplot as plt
    except ImportError: missing.append("matplotlib"); dependencies_ok = False
    try: from tkinter import ttk
    except ImportError: missing.append("tkinter.ttk"); dependencies_ok = False
    try: import glob
    except ImportError: missing.append("glob"); dependencies_ok = False
    try: import re
    except ImportError: missing.append("re"); dependencies_ok = False

    if not dependencies_ok:
        error_message = f"Missing required library/libraries: {', '.join(missing)}\n" \
                        "Please install them (e.g., pip install pandas numpy matplotlib)"
        try: err_root = tk.Tk(); err_root.withdraw(); messagebox.showerror("Dependency Error", error_message); err_root.destroy()
        except: print(f"ERROR: {error_message}")
    else:
        print(f"Script starting. Attempting to use data from: {os.path.abspath(LOG_DIRECTORY)}")
        if not os.path.isdir(os.path.abspath(LOG_DIRECTORY)):
             print(f"Warning: Log directory does not seem to exist yet: {os.path.abspath(LOG_DIRECTORY)}")
             print("It should be created by the C program.")
        create_gui()