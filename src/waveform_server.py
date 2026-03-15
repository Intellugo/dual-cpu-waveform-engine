# -*- coding: utf-8 -*-
import socket
import time
import matplotlib.pyplot as plt
import matplotlib.animation as animation
import matplotlib.colors as mcolors
import numpy as np
import re
import sys
import traceback
from collections import deque

# Configuration
TCP_HOST = '127.0.0.1'
TCP_PORT = 999
ANIMATION_INTERVAL_MS = 100 # Interval might need adjustment based on performance
NUM_SUBPLOTS = 6
NUM_CHANNELS = 32 # Total available channels from device
SAMPLES_PER_PACKET = 500
MAX_RETRIES = 3
RETRY_DELAY = 0.1
MAX_DATA_POINTS = 10000 # Max points *per channel* to store (reduced for potentially more active channels)
TIME_WINDOW_RAW = MAX_DATA_POINTS # Width of the X-axis in samples/units for each subplot

print(f"Plotting time window: {TIME_WINDOW_RAW} samples/units wide per subplot")

# --- Global State ---
# Data storage: Deque for each potential channel
channel_data = [deque(maxlen=MAX_DATA_POINTS) for _ in range(NUM_CHANNELS)]

# Subplot state
# Which channel ID is assigned to each subplot (-1 for none)
subplot_channel_assignments = [-1] * NUM_SUBPLOTS
# Line2D objects for each subplot
subplot_lines = [None] * NUM_SUBPLOTS
# Index of the currently active subplot for configuration (0-5)
active_subplot_index = 0

# Network state
sock = None
EXPECTED_PREFIX = b'\xff\x02PBR7\r'
PREFIX_LEN = len(EXPECTED_PREFIX)
# --- End Global State ---

# --- Plot Setup (Subplots) ---
# Create a 3x2 grid of subplots
fig, axes_grid = plt.subplots(3, 2, figsize=(12, 9), sharex=False) # Don't share X for independent zooming later
# Flatten the 2D array of axes into a 1D list for easier indexing
axes = axes_grid.flatten()

# Configure each subplot initially
for i, ax in enumerate(axes):
    ax.set_xlabel("Device Time Counter", fontsize=8)
    ax.set_ylabel("Value", fontsize=8)
    ax.tick_params(axis='both', which='major', labelsize=8)
    ax.grid(True)
    # Create an initial empty line object for each subplot
    subplot_lines[i], = ax.plot([], [], ',-', markersize=3) # Empty plot initially
    ax.set_ylim(-1100, 1100) # Set initial Y limits
    ax.set_xlim(0, TIME_WINDOW_RAW) # Set initial X limits
    ax.set_title(f"Subplot {i+1}: --", fontsize=10) # Default title

# Highlight the initially active subplot
axes[active_subplot_index].set_title(f"Subplot {active_subplot_index+1}: -- [ACTIVE]", fontsize=10, color='red')

fig.suptitle(f"F1-F6: Select Subplot | Up/Down: Change Channel | Del: Clear", fontsize=12)
plt.tight_layout(rect=[0, 0.03, 1, 0.95]) # Adjust layout to prevent title overlap

# --- End Plot Setup ---

# --- Custom exception ---
class CommunicationError(Exception):
    """Custom exception for critical communication failures."""
    pass

# --- Network functions (receive_all, receive_line, send_command, receive_data) ---
# These functions remain largely the same as in the previous multi-line version
# Ensure they handle timeouts and errors robustly.

def receive_all(sock, num_bytes):
    """ Receives exactly num_bytes from the socket. """
    buffer = bytearray()
    temp_timeout = sock.gettimeout()
    read_timeout = 2.0
    try:
        sock.settimeout(read_timeout)
        start_time = time.monotonic()
        while len(buffer) < num_bytes:
            if time.monotonic() - start_time > read_timeout:
                 raise socket.timeout(f"Timeout during receive_all after {read_timeout}s. Expected {num_bytes}, got {len(buffer)}.")
            remaining = num_bytes - len(buffer)
            try:
                chunk = sock.recv(min(remaining, 4096))
            except socket.timeout:
                 raise socket.timeout(f"Inner recv timeout during receive_all. Expected {num_bytes}, got {len(buffer)}.")
            except socket.error as e:
                raise ConnectionError(f"Socket error during receive_all: {e}")
            if not chunk:
                raise ConnectionError(f"Connection closed prematurely during receive_all. Expected {num_bytes}, received {len(buffer)} before close.")
            buffer.extend(chunk)
        return bytes(buffer)
    finally:
        try:
            sock.settimeout(temp_timeout)
        except socket.error as e:
            print(f"Warning: Could not restore original socket timeout in receive_all: {e}")

def receive_line(sock):
    """ Receives a line (terminated by newline) from the socket. """
    response_bytes = bytearray()
    temp_timeout = sock.gettimeout()
    line_timeout = max(0.5, RETRY_DELAY * 2 + 0.5)
    try:
        sock.settimeout(line_timeout)
        start_time = time.monotonic()
        while True:
            if time.monotonic() - start_time > line_timeout:
                 raise socket.timeout(f"Timeout ({line_timeout}s) waiting for newline in receive_line. Data received: {bytes(response_bytes)!r}")
            try:
                chunk = sock.recv(1)
            except socket.timeout:
                 raise socket.timeout(f"Inner recv timeout ({line_timeout}s) in receive_line. Data received: {bytes(response_bytes)!r}")
            except (ConnectionResetError, OSError, ConnectionError) as e:
                 print(f"Connection error during receive_line recv: {e}. Data: {bytes(response_bytes)!r}")
                 raise ConnectionError(f"Connection error receiving line: {e}")
            if not chunk:
                raise ConnectionError(f"Connection closed while reading line. Data received: {bytes(response_bytes)!r}")
            response_bytes.extend(chunk)
            if chunk == b'\n':
                try:
                    decoded_string = response_bytes.decode('utf-8', errors='ignore').strip()
                    return decoded_string
                except UnicodeDecodeError as e:
                    print(f"!!! ERROR: UnicodeDecodeError in receive_line: {e}. Raw: {bytes(response_bytes)!r}")
                    return None
    except socket.timeout as e:
        print(f"Timeout Error in receive_line: {e}")
        return None
    except ConnectionError as e:
        raise e
    except Exception as e:
        print(f"Unexpected error receiving line: {e}. Raw: {bytes(response_bytes)!r}")
        traceback.print_exc()
        return None
    finally:
        try:
            sock.settimeout(temp_timeout)
        except socket.error as e:
            print(f"Warning: Could not restore socket timeout in receive_line: {e}")

def send_command(sock, command_string):
    """ Sends a command and waits for ACK/NACK with retries. """
    if not sock:
        print("Error: send_command called with no socket.")
        return False
    if not command_string.endswith('\n'):
         command_string += '\n'
    command_bytes = command_string.encode('utf-8')
    for attempt in range(MAX_RETRIES):
        try:
            sock.sendall(command_bytes)
            response_text = receive_line(sock)
            if response_text is None:
                print(f"No ACK/NACK response received for: {command_string.strip()} (Attempt {attempt + 1}/{MAX_RETRIES}). Retrying...")
                time.sleep(RETRY_DELAY * 0.5)
                continue
            processed_response = response_text.strip().lstrip('\x00')
            if processed_response == 'ACK':
                return True
            elif processed_response == 'NACK':
                print(f"NACK received for: {command_string.strip()} (Attempt {attempt + 1}/{MAX_RETRIES}). Retrying...")
                time.sleep(RETRY_DELAY)
            else:
                print(f"Invalid response received: '{processed_response}' for {command_string.strip()}. Expected ACK/NACK. (Attempt {attempt + 1}/{MAX_RETRIES}). Retrying...")
                time.sleep(RETRY_DELAY)
        except (ConnectionError, socket.error, BrokenPipeError) as e:
            print(f"Connection error during send_command for '{command_string.strip()}': {e}. (Attempt {attempt + 1}/{MAX_RETRIES}).")
            if attempt < MAX_RETRIES - 1:
                 print("Attempting to reconnect...")
                 time.sleep(RETRY_DELAY)
                 if not connect_to_device(is_reconnect=True):
                     print("Reconnect failed during send_command retries. Giving up.")
                     return False
                 else:
                     print("Reconnected. Retrying command...")
                     continue
            else:
                print("Persistent connection error during send_command after retries. Command failed.")
                return False
        except Exception as e:
            print(f"Unexpected error during send_command for '{command_string.strip()}': {e}. (Attempt {attempt + 1}/{MAX_RETRIES}). Retrying...")
            traceback.print_exc()
            time.sleep(RETRY_DELAY)
    print(f"Failed to get ACK for '{command_string.strip()}' after {MAX_RETRIES} attempts.")
    return False

def receive_data(sock, expected_channel_id):
    """ Receives and parses data line for a specific expected channel. """
    if not sock: return None
    response_text = receive_line(sock)
    if response_text is None:
        print(f"receive_data: Failed to get line for channel {expected_channel_id+1}")
        return None
    parts = response_text.split(',')
    if len(parts) < 3:
        print(f"Incomplete data packet received (Chan {expected_channel_id+1}): Too few parts ({len(parts)}). Data: '{response_text[:150]}...'")
        return None
    try:
        received_channel_id = int(parts[0])
    except ValueError:
        print(f"Invalid Channel ID format (Chan {expected_channel_id+1}): '{parts[0]}'. Data: '{response_text[:150]}...'")
        return None
    if received_channel_id != expected_channel_id:
        print(f"!!! Channel ID Mismatch: Expected {expected_channel_id+1}, Got {received_channel_id+1}. Discarding packet. Data: '{response_text[:150]}...'")
        return None
    try:
        timestamp_counter = int(parts[1])
    except ValueError:
        print(f"Invalid Timestamp format (Chan {expected_channel_id+1}): '{parts[1]}'. Data: '{response_text[:150]}...'")
        return None
    samples_str = [p for p in parts[2:] if p.strip()]
    num_samples_received = len(samples_str)
    if num_samples_received != SAMPLES_PER_PACKET:
        print(f"Incorrect sample count (Chan {expected_channel_id+1}): Expected {SAMPLES_PER_PACKET}, Got {num_samples_received}. Data: '{response_text[:200]}...'")
        return None
    try:
        samples = np.array(samples_str, dtype=np.float32)
    except ValueError as e:
        print(f"Invalid numeric data in samples (Chan {expected_channel_id+1}): {e}. Data: '{response_text[:200]}...'")
        return None
    return timestamp_counter, samples

# --- End Network functions ---

# --- Connect function ---
def connect_to_device(is_reconnect=False):
    """ Connects/Reconnects to the TCP server and validates the prefix. Sets global sock."""
    global sock, EXPECTED_PREFIX, PREFIX_LEN, MAX_RETRIES, RETRY_DELAY, TCP_HOST, TCP_PORT
    if sock and is_reconnect:
        print("[Connect] Closing existing socket before reconnecting...")
        try: sock.close()
        except Exception as e: print(f"[Connect] Error closing old socket: {e}")
        finally: sock = None
    if sock and not is_reconnect: return True
    print(f"[Connect] {'Reconnecting' if is_reconnect else 'Connecting'} to {TCP_HOST}:{TCP_PORT}...")
    temp_sock = None
    for attempt in range(MAX_RETRIES):
        print(f"[Connect] Attempt {attempt + 1}/{MAX_RETRIES}...")
        try:
            temp_sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            try:
                temp_sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            except (socket.error, AttributeError, OSError) as e:
                print(f"[Connect] Warning: Could not set some socket options: {e}")
            connect_timeout = max(1.0, RETRY_DELAY * 3)
            temp_sock.settimeout(connect_timeout)
            temp_sock.connect((TCP_HOST, TCP_PORT))
            temp_sock.settimeout(None)
            print(f"[Connect] TCP connection established.")
            print("[Connect] Reading initial banner/prefix...")
            try:
                initial_banner = receive_all(temp_sock, PREFIX_LEN)
            except (ConnectionError, socket.timeout, socket.error) as e:
                 print(f"[Connect] Error receiving prefix: {e}. Closing socket.")
                 temp_sock.close()
                 temp_sock = None
                 time.sleep(RETRY_DELAY * 2)
                 continue
            if initial_banner == EXPECTED_PREFIX:
                print(f"[Connect] Prefix OK: {initial_banner!r}")
                sock = temp_sock
                print(f"[Connect] Successfully {'reconnected' if is_reconnect else 'connected'} and validated.")
                return True
            else:
                print(f"!!! CRITICAL ERROR: Expected prefix {EXPECTED_PREFIX!r} but received {initial_banner!r}.")
                print("[Connect] Closing connection due to incorrect prefix.")
                temp_sock.close()
                temp_sock = None
                return False
        except socket.timeout:
             print(f"[Connect] Connection attempt timed out after {connect_timeout}s.")
             if temp_sock: temp_sock.close(); temp_sock = None
             time.sleep(RETRY_DELAY)
        except ConnectionRefusedError:
            print(f"[Connect] Connection refused. Is the server running on {TCP_HOST}:{TCP_PORT}?")
            if temp_sock: temp_sock.close(); temp_sock = None
            time.sleep(RETRY_DELAY * 2)
        except socket.gaierror as e:
            print(f"[Connect] Address-related error connecting to {TCP_HOST}: {e}. Check hostname/IP.")
            if temp_sock: temp_sock.close(); temp_sock = None
            return False
        except socket.error as e:
             print(f"[Connect] Socket error during connection: {e}")
             if temp_sock: temp_sock.close(); temp_sock = None
             time.sleep(RETRY_DELAY) # Wait before retrying generic socket errors
        except Exception as e:
            print(f"[Connect] Unexpected error during connection attempt: {e}")
            traceback.print_exc()
            if temp_sock: temp_sock.close(); temp_sock = None
            time.sleep(RETRY_DELAY) # Wait before retrying
    print(f"[Connect] Failed to connect after {MAX_RETRIES} attempts.")
    sock = None
    return False
# --- End Connect function ---

# --- Key Press Handler ---
def update_subplot_titles():
    """ Helper function to update all subplot titles based on assignments and active index. """
    global axes, subplot_channel_assignments, active_subplot_index
    for i, ax in enumerate(axes):
        channel_id = subplot_channel_assignments[i]
        title_str = f"SP {i+1}: "
        if channel_id != -1:
            title_str += f"Ch {channel_id + 1}"
        else:
            title_str += "--"

        color = 'black'
        if i == active_subplot_index:
            title_str += " [ACTIVE]"
            color = 'red'

        ax.set_title(title_str, fontsize=10, color=color)

def on_key_press(event):
    """ Handles F1-F6 (select subplot), Up/Down (change channel), Del (clear channel). """
    global active_subplot_index, subplot_channel_assignments, axes, fig, channel_data, subplot_lines

    if event.key is None: return

    prev_active_subplot_index = active_subplot_index
    channel_changed = False
    new_channel_id = -1 # Initialize

    # Subplot Selection (F1-F6)
    if event.key.startswith('f') and event.key[1:].isdigit():
        try:
            f_key_num = int(event.key[1:])
            if 1 <= f_key_num <= NUM_SUBPLOTS:
                active_subplot_index = f_key_num - 1
                print(f"Selected Subplot {active_subplot_index + 1}")
        except ValueError:
            pass # Ignore if not a valid F-key number

    # Channel Modification for Active Subplot (Up/Down/Delete)
    elif event.key == 'up':
        current_channel = subplot_channel_assignments[active_subplot_index]
        new_channel_id = (current_channel + 1) % NUM_CHANNELS # Wrap around
        subplot_channel_assignments[active_subplot_index] = new_channel_id
        print(f"Subplot {active_subplot_index + 1} set to Channel {new_channel_id + 1}")
        channel_changed = True
    elif event.key == 'down':
        current_channel = subplot_channel_assignments[active_subplot_index]
        # Handle wrapping from 0 or -1 to the highest channel
        if current_channel <= 0: # Includes -1 (no channel)
             new_channel_id = NUM_CHANNELS - 1
        else:
             new_channel_id = current_channel - 1
        subplot_channel_assignments[active_subplot_index] = new_channel_id
        print(f"Subplot {active_subplot_index + 1} set to Channel {new_channel_id + 1}")
        channel_changed = True
    elif event.key == 'delete':
        if subplot_channel_assignments[active_subplot_index] != -1:
            print(f"Clearing Channel from Subplot {active_subplot_index + 1}")
            subplot_channel_assignments[active_subplot_index] = -1
            new_channel_id = -1
            # Clear the data on the line object for this subplot
            if subplot_lines[active_subplot_index]:
                 subplot_lines[active_subplot_index].set_data([], [])
            channel_changed = True # Mark as changed to trigger redraw/title update

    # Update Titles if active subplot changed or channel assigned/cleared
    if active_subplot_index != prev_active_subplot_index or channel_changed:
        update_subplot_titles()

        # If channel changed, immediately plot historical data
        if channel_changed:
             ax = axes[active_subplot_index]
             line = subplot_lines[active_subplot_index]
             assigned_ch = subplot_channel_assignments[active_subplot_index]

             if assigned_ch != -1:
                 # Plot historical data
                 historical_data = list(channel_data[assigned_ch])
                 if historical_data:
                     times = [item[0] for item in historical_data]
                     values = [item[1] for item in historical_data]
                     line.set_data(times, values)
                     # Rescale based on this historical data
                     latest_time = times[-1]
                     earliest_time = latest_time - TIME_WINDOW_RAW
                     ax.set_xlim(earliest_time - (TIME_WINDOW_RAW * 0.05), latest_time + (TIME_WINDOW_RAW * 0.05))
                     ax.relim()
                     ax.autoscale_view(True, True, True) # Autoscale both axes
                 else:
                     # No historical data, clear line and reset axes
                     line.set_data([], [])
                     ax.set_xlim(0, TIME_WINDOW_RAW)
                     ax.set_ylim(-1100, 1100) # Reset Y limits
             else:
                 # Channel cleared, ensure line is empty and axes reset
                 line.set_data([], [])
                 ax.set_xlim(0, TIME_WINDOW_RAW)
                 ax.set_ylim(-1100, 1100) # Reset Y limits


        # Redraw the figure
        try:
            fig.canvas.draw_idle()
        except Exception as e:
            print(f"Error during canvas redraw on key press: {e}")

# --- End Key Press Handler ---

# --- Update Plot Function ---
def update_plot(frame):
    """ Fetches data for required channels and updates all subplots. """
    global subplot_channel_assignments, channel_data, sock, subplot_lines, axes, TIME_WINDOW_RAW

    # --- Connection Check ---
    if not sock:
        print("No active connection. Attempting to reconnect...")
        if connect_to_device(is_reconnect=True):
            print("Reconnected successfully.")
        else:
            print("Failed to reconnect. Stopping animation.")
            try: plt.close(fig)
            except Exception: pass
            return () # Stop animation

    # --- Identify Channels to Fetch ---
    # Get unique, valid channel IDs currently assigned to subplots
    unique_channels_to_fetch = set(ch_id for ch_id in subplot_channel_assignments if ch_id != -1)

    if not unique_channels_to_fetch:
        # If no channels are assigned, just return existing line objects
        return subplot_lines # Return the list of (possibly empty) line objects

    # --- Fetch Data ---
    new_data_packets = {} # Store newly fetched data temporarily
    for channel_id in unique_channels_to_fetch:
        if not sock: break # Stop fetching if connection lost mid-way

        # print(f"  Requesting data for Ch {channel_id + 1}") # Verbose
        command_string = f"GET_DATA {channel_id} 1"
        ack_received = send_command(sock, command_string)
        if ack_received:
            data = receive_data(sock, channel_id)
            if data:
                timestamp_counter, samples = data
                base_time_raw = timestamp_counter
                num_samples_received = len(samples)
                packet_data = []
                for i in range(num_samples_received):
                    raw_time = base_time_raw + i
                    packet_data.append((raw_time, samples[i]))
                if packet_data:
                    new_data_packets[channel_id] = packet_data

    # --- Update Global Data Storage ---
    for ch_id, packet in new_data_packets.items():
        channel_data[ch_id].extend(packet)

    # --- Update Subplots ---
    active_lines = [] # Keep track of artists actually updated
    for subplot_index, assigned_channel_id in enumerate(subplot_channel_assignments):
        line = subplot_lines[subplot_index]
        ax = axes[subplot_index]
        active_lines.append(line) # Add the line object for this subplot to the return list

        if assigned_channel_id != -1:
            # This subplot has a channel assigned
            current_data = list(channel_data[assigned_channel_id]) # Snapshot deque

            if current_data:
                times = [item[0] for item in current_data]
                values = [item[1] for item in current_data]

                # Update line data
                line.set_data(times, values)

                # Update X limits for scrolling window effect
                latest_time = times[-1]
                earliest_time_to_show = latest_time - TIME_WINDOW_RAW
                ax.set_xlim(earliest_time_to_show - (TIME_WINDOW_RAW * 0.05), latest_time + (TIME_WINDOW_RAW * 0.05))

                # Autoscale Y axis for this subplot based on its current data
                ax.relim()
                # Use scalex/scaley arguments for compatibility
                ax.autoscale_view(scalex=False, scaley=True) # Autoscale only Y axis

            # else: No data yet for this channel, line remains empty, limits don't change

        # else: No channel assigned, line remains empty, limits don't change unless cleared by keypress

    return active_lines # Return all line objects associated with the subplots

# --- Main Execution Block ---
if __name__ == "__main__":
    ani = None
    main_sock_initially_connected = False
    try:
        print("--- Dual-CPU Waveform Generator ---")
        print(f"Attempting initial connection to {TCP_HOST}:{TCP_PORT}...")
        if connect_to_device():
             main_sock_initially_connected = True
        else:
             print("Could not establish initial connection. Exiting.")
             sys.exit(1)

        if main_sock_initially_connected:
            print("Connection successful. Starting plotting...")
            fig.canvas.mpl_connect('key_press_event', on_key_press)
            print(f"\n--- Controls ---")
            print(f"- F1-F6: Select active subplot (shown in red).")
            print(f"- Up/Down Arrows: Cycle through channels (1-{NUM_CHANNELS}) for the active subplot.")
            print(f"- Delete Key: Clear channel assignment for the active subplot.")
            print(f"- Close the plot window or press Ctrl+C in terminal to exit.")
            print(f"---------------\n")

            # Start animation
            # **** USE blit=False FOR ROBUST AXIS UPDATES ****
            ani = animation.FuncAnimation(fig, update_plot,
                                          interval=ANIMATION_INTERVAL_MS,
                                          cache_frame_data=False,
                                          blit=False, # Use False for robust axis label updates
                                          save_count=50)

            plt.show()
            print("Plot window closed by user.")

    except KeyboardInterrupt:
        print("\nKeyboardInterrupt received. Exiting gracefully...")
    except Exception as e:
         print(f"\n--- An unexpected error occurred in the main block ---")
         print(f"Error: {e}")
         traceback.print_exc()
         try:
             if plt.fignum_exists(fig.number):
                 plt.close(fig)
         except Exception as close_err:
             print(f"Error closing plot window during exception handling: {close_err}")

    finally:
        print("\nPerforming final cleanup...")
        if ani and hasattr(ani, 'event_source') and ani.event_source:
             try:
                 print("Stopping animation timer...")
                 ani.event_source.stop()
             except Exception as stop_err:
                  print(f"Error stopping animation timer: {stop_err}")
        if sock:
            print("Closing TCP connection...")
            try:
                sock.shutdown(socket.SHUT_RDWR)
                sock.close()
                print("TCP connection closed.")
            except (socket.error, OSError, Exception) as e:
                print(f"Error closing socket during final cleanup: {e}")
        else:
             print("Socket was already closed or not initially connected.")
        plt.close('all')
        print("Program finished.")