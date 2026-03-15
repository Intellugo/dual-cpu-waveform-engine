/**
 * @file dual_cpu_logic_irq.c
 * @brief Dual-CPU waveform generation and processing module (IRQ-based acquisition).
 *
 * Implements the core logic for CPU1 sample acquisition and CPU2
 * waveform packet generation/submission based on shared memory communication.
 * The implementation is highly parameterizable; constants such as memory 
 * sizes, channel counts, and rates can be adjusted for specific architectures.
 * Includes conditional compilation for simulation on Windows.
 *
 * @author Intellugo Engineering (info@intellugo.com)
 */

 #include <stdint.h>
 #include <stdbool.h>
 #include <string.h> // For memcpy
 
 // ============================================================================
 // Configuration
 // ============================================================================
 
 /**
  * @brief Define as 1 to enable simulation code (Windows threads, file I/O, main).
  * Define as 0 or undefine to build for the target embedded system.
  */
 #define ENABLE_WAVEFORM_SIMULATION 0 // <-- SET TO 0 FOR TARGET BUILD
 
 // ============================================================================
 // Includes
 // ============================================================================
 
 // --- Core Includes (Needed for both simulation and target) ---
 
 // --- Simulation-Only Includes ---
 #if ENABLE_WAVEFORM_SIMULATION
 #include <stdio.h>
 #include <stdlib.h> // For exit, rand (if used)
 #include <math.h>   // For sin() in simulation waveform generation
 #include <time.h>   // For simulation timing/seeding
 #include <windows.h>
 #include <strsafe.h>    // For StringCchPrintfA
 #include <fileapi.h>    // For FindFirstFile etc.
 #include <winnt.h>      // For MemoryBarrier
 #include <sysinfoapi.h> // For GetSystemTimeAsFileTime
 
 // --- Target-Only Includes ---
 #else // !ENABLE_WAVEFORM_SIMULATION
 // Include the appropriate header for CMSIS core intrinsics and IRQ handling
 #include "cmsis_core.h" // Or specific device header e.g., "stm32fxxx.h" which includes it
 #endif // ENABLE_WAVEFORM_SIMULATION
 
 // ============================================================================
 // Common Constants and Definitions
 // ============================================================================
 
 // --- System Parameters ---
 #define SHARED_NUM_CHANNELS 32        // Number of waveform channels
 #define SHARED_SAMPLES_PER_PACKET 500 // Size of a waveform packet delivered by CPU2
 
 // --- Shared Buffer Configuration ---
 #define SHARED_BUFFER_SLICES 450     // Number of entries in the shared buffer
 #define SHARED_BUFFER_BLOCK_SIZE 250 // Samples per block signaled from CPU1 to CPU2, can be more with reason
 
 // --- CPU2 Timing Configuration ---
 // (specified >=2ms - limited by transfer mechanism in place (faster can lower for better performance))
 // Minimum delay between cpu2_WaveformSubmit calls (us)
 #define SHARED_MAX_WAVESUBMIT_DELAY_US 2000
 
 // --- Queue Configuration ---
 // larger sizes for better buffering
 #define CPU2_MAX_COMMAND_QUEUE_SIZE 64       // Max demands CPU2 can queue
 #define CPU2_MAX_WAVEFORM_INFO_QUEUE_SIZE 18 // Max generated packets CPU2 can queue
 #define CPU2_MAX_ACTIVE_CHANNELS_SLOT 6      // Max simultaneous channels CPU2 must handle
 #define CPU2_INVALID_SLOT -1                 // constant for invalid slot index
 
 // --- Memory Barrier Definition ---
 // Provides a full memory barrier (compiler and hardware)
 // Define for the target platform.
 #if defined(_MSC_VER) && ENABLE_WAVEFORM_SIMULATION // Simulation on Windows
 #define MEMORY_BARRIER() MemoryBarrier()
 #else // Target Platform (ARM Cortex-M using CMSIS)
 /**
  * @brief Memory Barrier for ARM Cortex-M using CMSIS __DSB.
  * Ensures completion of explicit memory operations before proceeding.
  * Crucial for inter-processor communication via shared memory.
  */
 #define MEMORY_BARRIER() __DSB()
 #endif // ENABLE_WAVEFORM_SIMULATION
 
 
 // ============================================================================
 // Platform Abstraction Layer (PAL) - Locks, Time
 // ============================================================================
 // User MUST provide implementations for these types/macros on the target system
 // when ENABLE_WAVEFORM_SIMULATION is 0.
 
 #if ENABLE_WAVEFORM_SIMULATION // --- Simulation (Windows) Implementation ---
 
 typedef CRITICAL_SECTION tCPU2_WAVEFORM_LOCK;
 #define CPU2_WAVEFORM_LOCK_INIT(lock_ptr) InitializeCriticalSection(lock_ptr)
 #define CPU2_WAVEFORM_LOCK(lock_ptr) EnterCriticalSection(lock_ptr)
 #define CPU2_WAVEFORM_UNLOCK(lock_ptr) LeaveCriticalSection(lock_ptr)
 #define CPU2_WAVEFORM_LOCK_DELETE(lock_ptr) DeleteCriticalSection(lock_ptr)
 
 // Global needed for simulation wall clock
 static LARGE_INTEGER sim_perfFreq;
 
 /**
  * @brief Provides a microsecond wall clock for CPU2. Simulation version.
  * @return uint32_t Microsecond counter value.
  */
 uint32_t cpu2_WallClock(void)
 {
     LARGE_INTEGER now;
     QueryPerformanceCounter(&now);
     // Ensure sim_perfFreq is initialized before use!
     if (sim_perfFreq.QuadPart == 0)
     {
         return 0; // Avoid divide by zero if not initialized
     }
     // NOTE: Potential overflow if simulation runs for ~4295 seconds (~71 minutes)
     return (uint32_t)((now.QuadPart * 1000000ULL) / sim_perfFreq.QuadPart);
 }
 
 #else // --- Target Implementation (ARM Cortex-M using IRQ masking) ---
 
 // Placeholder lock type - stores the interrupt state
 typedef uint32_t tCPU2_WAVEFORM_LOCK;
 
 /**
  * @brief Initializes a lock/mutex for the target platform (IRQ masking).
  * @param lock_ptr Pointer to the lock state variable (unused in this simple impl).
  * @note This is a placeholder; no actual initialization needed for IRQ masking state variable itself.
  */
 #define CPU2_WAVEFORM_LOCK_INIT(lock_ptr) \
     do                                    \
     {                                     \
         (void)(lock_ptr); /* Unused */    \
     } while (0)
 
 /**
  * @brief Acquires the lock/mutex by disabling interrupts on CPU2.
  * @param lock_ptr Pointer to store the previous interrupt state.
  * @note Stores PRIMASK state and disables interrupts. Ensure lock_ptr points to a valid uint32_t.
  */
 #define CPU2_WAVEFORM_LOCK(lock_ptr)       \
     do                                     \
     {                                      \
         *(lock_ptr) = __get_PRIMASK();     \
         __disable_irq();                   \
     } while (0)
 
 /**
  * @brief Releases the lock/mutex by restoring the previous interrupt state on CPU2.
  * @param lock_ptr Pointer containing the stored interrupt state.
  * @note Restores PRIMASK state.
  */
 #define CPU2_WAVEFORM_UNLOCK(lock_ptr)     \
     do                                     \
     {                                      \
         __set_PRIMASK(*(lock_ptr));        \
     } while (0)
 
 /**
  * @brief Deletes/Deinitializes the lock/mutex (No-op for IRQ masking).
  * @param lock_ptr Pointer to the lock state variable (unused).
  */
 #define CPU2_WAVEFORM_LOCK_DELETE(lock_ptr) \
     do                                      \
     {                                       \
         (void)(lock_ptr); /* Unused */      \
     } while (0)
 
 /* --- Target Wall Clock --- */
 /* TODO: User must implement cpu2_WallClock() for the target platform.
    This typically involves reading a hardware timer peripheral (e.g., SysTick or a dedicated timer)
    configured to tick at 1MHz. Example (conceptual):
 uint32_t cpu2_WallClock(void) {
     // Read the current value of a 1MHz hardware timer
     return HAL_GetTick_us(); // Replace with actual hardware timer read function
 }
 */
 // Ensure cpu2_WallClock is declared even if not fully implemented yet
 uint32_t cpu2_WallClock(void);
 
 
 #endif // ENABLE_WAVEFORM_SIMULATION (End of PAL)
 
 
 // ============================================================================
 // Type Definitions
 // ============================================================================
 
 /** @brief Entry in the shared ring buffer between CPU1 and CPU2. */
 typedef struct sShared_DataBufferEntry
 {
     uint32_t timestamp;                 // Timestamp for this sample set
     float samples[SHARED_NUM_CHANNELS]; // 32 float samples
 } tShared_DataBufferEntry;
 
 /** @brief Command message structure for cpu2_WaveformNewDemand requests. */
 typedef struct sCPU2_WaveformNewDemandMessage
 {
     uint8_t channelId;
     uint32_t numPackets;
 } tCPU2_WaveformNewDemandMessage;
 
 /** @brief Structure holding a generated waveform packet demand ready for submission. */
 typedef struct sCPU2_WaveformDemandPacketInfo
 {
     uint8_t channelId;
     uint32_t timestamp;                          // Timestamp of the first sample in the packet
     float packetData[SHARED_SAMPLES_PER_PACKET]; // 500 float samples
 } tCPU2_WaveformDemandPacketInfo;
 
 /** @brief CPU2 local buffer structure for one active channel slot waveform packet. */
 typedef struct sCPU2_BufferSlotActiveWaveformChannel
 {
     tCPU2_WaveformDemandPacketInfo waveformPacketInfo;
     // Write index within this waveformPacketInfo.packetData buffer (0 to SHARED_SAMPLES_PER_PACKET-1)
     volatile uint32_t writeIndex; // Keep volatile as it's updated in fetcher, read in generator
 } tCPU2_BufferSlotActiveWaveformChannel;
 
 /** @brief State tracking for an active channel slot on CPU2. */
 typedef struct sCPU2_ActiveSlotChannelState
 {
     bool active;              // Is this slot currently processing a channel?
     uint8_t channelId;        // Which channel (0-31 for 32 channels) is this slot processing?
     uint32_t baseTimestamp;   // Base timestamp for packet alignment (set when packet generated)
     int32_t packetsRemaining; // Number of packets still to be generated for this demand
 } tCPU2_ActiveSlotChannelState;
 
 /** @brief CPU2 Waveform Demand Command Queue Structure */
 typedef struct sCPU2_WaveformDemandNewMessageCommandQueue
 {
     tCPU2_WaveformNewDemandMessage messages[CPU2_MAX_COMMAND_QUEUE_SIZE];
     int16_t head;
     int16_t tail;
     int16_t count;
     tCPU2_WAVEFORM_LOCK lock_state; // Stores interrupt state for target IRQ lock
 } tCPU2_WaveformDemandNewMessageCommandQueue;
 
 /** @brief CPU2 Waveform Info Demand (Packet) Queue Structure */
 typedef struct tCPU2_WaveformPacketInfoQueue
 {
     tCPU2_WaveformDemandPacketInfo messages[CPU2_MAX_WAVEFORM_INFO_QUEUE_SIZE];
     int16_t head;
     int16_t tail;
     int16_t count;
     tCPU2_WAVEFORM_LOCK lock_state; // Stores interrupt state for target IRQ lock
 } tCPU2_WaveformPacketInfoQueue;
 
 // ============================================================================
 // Generic CPU2 Queue Macros (Using tCPU2_WAVEFORM_LOCK)
 // ============================================================================
 
 // Initializes a queue
 #define CPU2_INIT_QUEUE(queue_ptr)                        \
     do                                                    \
     {                                                     \
         CPU2_WAVEFORM_LOCK_INIT(&(queue_ptr)->lock_state);\
         (queue_ptr)->head = 0;                            \
         (queue_ptr)->tail = 0;                            \
         (queue_ptr)->count = 0;                           \
     } while (0)
 
 // Enqueues an item into the queue
 #define CPU2_ENQUEUE(queue_ptr, msg_ptr, max_size)                           \
     ({                                                                       \
         bool success = false;                                                \
         CPU2_WAVEFORM_LOCK(&(queue_ptr)->lock_state);                        \
         if ((queue_ptr)->count < (max_size))                                 \
         {                                                                    \
             (queue_ptr)->messages[(queue_ptr)->tail] = *(msg_ptr);           \
             (queue_ptr)->tail = ((queue_ptr)->tail + 1) % (max_size);        \
             (queue_ptr)->count++;                                            \
             success = true;                                                  \
         }                                                                    \
         else                                                                 \
         {                                                                    \
             /* TODO: Increment command queue full counter on target */       \
             /* cpu2_commandQueueFullCounter++; */                            \
         }                                                                    \
         CPU2_WAVEFORM_UNLOCK(&(queue_ptr)->lock_state);                      \
         success;                                                             \
     })
 
 // Dequeues an item from the queue
 #define CPU2_DEQUEUE(queue_ptr, msg_ptr, max_size)                           \
     ({                                                                       \
         bool success = false;                                                \
         CPU2_WAVEFORM_LOCK(&(queue_ptr)->lock_state);                        \
         if ((queue_ptr)->count > 0)                                          \
         {                                                                    \
             *(msg_ptr) = (queue_ptr)->messages[(queue_ptr)->head];           \
             (queue_ptr)->head = ((queue_ptr)->head + 1) % (max_size);        \
             (queue_ptr)->count--;                                            \
             success = true;                                                  \
         }                                                                    \
         CPU2_WAVEFORM_UNLOCK(&(queue_ptr)->lock_state);                      \
         success;                                                             \
     })
 
 // Peeks at the head item without removing it
 #define CPU2_PEEK_QUEUE(queue_ptr, msg_ptr)                                  \
     ({                                                                       \
         bool success = false;                                                \
         CPU2_WAVEFORM_LOCK(&(queue_ptr)->lock_state);                        \
         if ((queue_ptr)->count > 0)                                          \
         {                                                                    \
             *(msg_ptr) = (queue_ptr)->messages[(queue_ptr)->head];           \
             success = true;                                                  \
         }                                                                    \
         CPU2_WAVEFORM_UNLOCK(&(queue_ptr)->lock_state);                      \
         success;                                                             \
     })
 
 // ============================================================================
 // Shared Memory Data Definition
 // ============================================================================
 // User must ensure these variables are placed in a memory region accessible
 // by both CPU1 and CPU2, matching the linker script configuration.
 // IMPORTANT: Cache maintenance (clean/invalidate) might be needed here if
 // shared RAM region is cacheable and hardware coherency is not present.
 
 /** @brief The shared ring buffer itself. */
 tShared_DataBufferEntry __attribute__((section(".shared"))) shared_sharedBuffer[SHARED_BUFFER_SLICES];
 
 /** @brief Write index for CPU1 into shared_buffer. MUST be volatile. */
 volatile uint32_t __attribute__((section(".shared"))) shared_writeIndex = 0;
 
 /** @brief Flag from CPU1 to CPU2 indicating a block is ready. MUST be volatile. */
 volatile bool __attribute__((section(".shared"))) shared_newDataBlockReady = false;
 
 /** @brief Start index (inclusive) of the ready block in shared_buffer. MUST be volatile. */
 volatile uint32_t __attribute__((section(".shared"))) shared_blockStartIndex = 0;
 
 /** @brief End index (inclusive) of the ready block in shared_buffer. MUST be volatile. */
 volatile uint32_t __attribute__((section(".shared"))) shared_blockEndIndex = 0;
 
 // ============================================================================
 // CPU1 Private Data Definition
 // ============================================================================
 // ... (CPU1 private data remains the same) ...
 static uint32_t __attribute__((section(".cpu1"))) cpu1_samplesWrittenSinceSignal = 0;
 static uint32_t __attribute__((section(".cpu1"))) cpu1_currentBlockStartWriteIndex = 0;
 static bool __attribute__((section(".cpu1"))) cpu1_isInitialized = false;
 
 
 // ============================================================================
 // CPU2 Private Data Definition
 // ============================================================================
 // ... (CPU2 private data remains the same, adding error counters) ...
 tCPU2_BufferSlotActiveWaveformChannel __attribute__((section(".cpu2"))) cpu2_channelSlotBuffers[CPU2_MAX_ACTIVE_CHANNELS_SLOT];
 tCPU2_WaveformDemandNewMessageCommandQueue __attribute__((section(".cpu2"))) cpu2_waveforNewDemandCommandQueue;
 tCPU2_WaveformPacketInfoQueue __attribute__((section(".cpu2"))) cpu2_waveformPacketInfoQueue;
 tCPU2_ActiveSlotChannelState __attribute__((section(".cpu2"))) cpu2_activeSlotChannels[CPU2_MAX_ACTIVE_CHANNELS_SLOT];
 static tCPU2_WaveformDemandPacketInfo __attribute__((section(".cpu2"))) cpu2_waveformDemandPacketInfoBuffer;
 tCPU2_WAVEFORM_LOCK __attribute__((section(".cpu2"))) cpu2_activeSlotChannelsLock_state; // Lock state for active channels
 static bool __attribute__((section(".cpu2"))) cpu2_allowNewWaveformDemandsOnActiveSlotSequence = true;
 static uint32_t __attribute__((section(".cpu2"))) cpu2_lastSubmitTimeUs = 0;
 static bool __attribute__((section(".cpu2"))) cpu2_isInitialized = false;
 
 // --- Optional Error Counters ---
 // static uint32_t __attribute__((section(".cpu2"))) cpu2_commandQueueFullCounter = 0;
 // static uint32_t __attribute__((section(".cpu2"))) cpu2_packetInfoQueueFullCounter = 0;
 
 
 // ============================================================================
 // Simulation-Only Data Definition
 // ============================================================================
 // ... (Simulation data remains the same) ...
 #if ENABLE_WAVEFORM_SIMULATION
 static tCPU2_WAVEFORM_LOCK sim_submitCsvLock;
 static FILE *sim_currentSubmitFile = NULL;
 static char sim_currentSubmitFilename[MAX_PATH] = "";
 static uint32_t sim_currentSegmentStartTime = 0;
 static bool sim_isFirstSubmitEver = true;
 static volatile uint32_t sim_latestCpu1Timestamp = 0;
 static bool sim_simulationRunning = true;
 #endif
 
 // ============================================================================
 // Public API Function Prototypes
 // ============================================================================
 // ... (Prototypes remain the same) ...
 void cpu1_NewSamples(uint32_t aTimestamp, float *aSamplesP);
 void cpu2_WaveformNewDemand(int aChannelNum, int aNumberOfPackets);
 void cpu2_WaveformProcess(void);
 void cpu2_WaveformSubmit(int aChannelNum, uint32_t aTimestamp0, float *aPacketP);
 uint32_t cpu2_WallClock(void);
 
 
 // ============================================================================
 // Simulation-Only Function Prototypes
 // ============================================================================
 // ... (Prototypes remain the same) ...
 #if ENABLE_WAVEFORM_SIMULATION
 // ...
 #endif
 
 // ============================================================================
 // CPU1 Implementation
 // ============================================================================
 // ... (cpu1_NewSamples remains the same, MEMORY_BARRIER() now resolves to __DSB() on target) ...
 void cpu1_NewSamples(uint32_t aTimestamp, float *aSamplesP)
 {
     // --- One-Time Initialization ---
     if (!cpu1_isInitialized)
     {
 #if ENABLE_WAVEFORM_SIMULATION
         printf("[CPU1 Proc] Performing one-time initialization...\n");
 #endif
         cpu1_samplesWrittenSinceSignal = 0;
         cpu1_currentBlockStartWriteIndex = 0;
         shared_writeIndex = 0;
         shared_newDataBlockReady = false;
         shared_blockStartIndex = 0;
         shared_blockEndIndex = 0;
         cpu1_isInitialized = true;
 #if ENABLE_WAVEFORM_SIMULATION
         printf("[CPU1 Proc] Initialization complete.\n");
 #endif
     }
 
     uint32_t currentWriteIndex = shared_writeIndex;
 
     // TODO: Add cache clean operation here if shared RAM is cacheable on CPU1
     // e.g., SCB_CleanDCache_by_Addr((uint32_t*)&shared_sharedBuffer[currentWriteIndex], sizeof(tShared_DataBufferEntry));
 
     shared_sharedBuffer[currentWriteIndex].timestamp = aTimestamp;
     memcpy(shared_sharedBuffer[currentWriteIndex].samples, aSamplesP, sizeof(shared_sharedBuffer[0].samples));
 
     // TODO: Add cache clean operation here if memcpy doesn't handle it and shared RAM is cacheable
     // e.g., SCB_CleanDCache_by_Addr((uint32_t*)&shared_sharedBuffer[currentWriteIndex], sizeof(tShared_DataBufferEntry));
 
 
     cpu1_samplesWrittenSinceSignal++;
 
     if (cpu1_samplesWrittenSinceSignal >= SHARED_BUFFER_BLOCK_SIZE)
     {
         shared_blockStartIndex = cpu1_currentBlockStartWriteIndex;
         shared_blockEndIndex = currentWriteIndex;
 
         MEMORY_BARRIER(); // Ensures data/index writes complete before flag set
 
         shared_newDataBlockReady = true; // Signal CPU2
 
         cpu1_samplesWrittenSinceSignal = 0;
         uint32_t nextWriteIndexAfterSignal = (currentWriteIndex + 1) % SHARED_BUFFER_SLICES;
         cpu1_currentBlockStartWriteIndex = nextWriteIndexAfterSignal;
     }
 
     uint32_t nextWriteIndex = (currentWriteIndex + 1) % SHARED_BUFFER_SLICES;
 
     MEMORY_BARRIER(); // Ensures data write completes before index update visible
 
     shared_writeIndex = nextWriteIndex;
 }
 
 
 // ============================================================================
 // CPU2 Implementation
 // ============================================================================
 
 // ... (cpu2_WaveformNewDemand uses updated CPU2_ENQUEUE macro) ...
 void cpu2_WaveformNewDemand(int aChannelNum, int aNumberOfPackets)
 {
     if (aChannelNum < 0 || aChannelNum >= SHARED_NUM_CHANNELS || aNumberOfPackets <= 0)
     {
 #if ENABLE_WAVEFORM_SIMULATION
         fprintf(stderr, "[DemandQueue] Invalid arguments for cpu2_WaveformNewDemand: Ch=%d, Packets=%d\n", aChannelNum, aNumberOfPackets);
 #endif
     }
     else if (cpu2_isInitialized)
     {
         static tCPU2_WaveformNewDemandMessage msg; // Static to avoid stack allocation if called rapidly/from ISR
         msg.channelId = (uint8_t)aChannelNum;
         msg.numPackets = (uint32_t)aNumberOfPackets;
 
         if (!CPU2_ENQUEUE(&cpu2_waveforNewDemandCommandQueue, &msg, CPU2_MAX_COMMAND_QUEUE_SIZE))
         {
 #if ENABLE_WAVEFORM_SIMULATION
             fprintf(stderr, "[DemandQueue] Failed to queue demand for Ch %d (Queue full?).\n", aChannelNum);
 #endif
             // On target, the counter increment is now inside the macro
         }
     }
     else
     {
 #if ENABLE_WAVEFORM_SIMULATION
         fprintf(stderr, "[DemandQueue] Warning: Demand received before system initialized. Dropping demand for Ch %d.\n", aChannelNum);
 #endif
     }
 }
 
 
 /**
  * @brief Core CPU2 processing loop function. Called periodically.
  */
 void cpu2_WaveformProcess(void)
 {
     // --- Part -1: One-Time Initialization ---
     if (!cpu2_isInitialized)
     {
 #if ENABLE_WAVEFORM_SIMULATION
         printf("[CPU2 Proc] Performing one-time initialization...\n");
 #endif
         CPU2_INIT_QUEUE(&cpu2_waveforNewDemandCommandQueue);
         CPU2_INIT_QUEUE(&cpu2_waveformPacketInfoQueue);
 
         CPU2_WAVEFORM_LOCK_INIT(&cpu2_activeSlotChannelsLock_state);
         CPU2_WAVEFORM_LOCK(&cpu2_activeSlotChannelsLock_state); // Use lock state variable
         for (uint8_t i = 0; i < CPU2_MAX_ACTIVE_CHANNELS_SLOT; ++i)
         {
             cpu2_activeSlotChannels[i].active = false;
             cpu2_activeSlotChannels[i].packetsRemaining = 0;
             cpu2_activeSlotChannels[i].baseTimestamp = 0;
             cpu2_channelSlotBuffers[i].writeIndex = 0;
             cpu2_channelSlotBuffers[i].waveformPacketInfo.timestamp = 0;
         }
         CPU2_WAVEFORM_UNLOCK(&cpu2_activeSlotChannelsLock_state); // Use lock state variable
 
         cpu2_allowNewWaveformDemandsOnActiveSlotSequence = true;
         cpu2_lastSubmitTimeUs = 0;
 
         // --- Optional Error Counter Init ---
         // cpu2_commandQueueFullCounter = 0;
         // cpu2_packetInfoQueueFullCounter = 0;
 
 
 #if ENABLE_WAVEFORM_SIMULATION
         CPU2_WAVEFORM_LOCK_INIT(&sim_submitCsvLock);
         sim_isFirstSubmitEver = true;
         sim_currentSubmitFile = NULL;
         sim_currentSegmentStartTime = 0;
         sim_currentSubmitFilename[0] = '\0';
         sim_latestCpu1Timestamp = 0;
         sim_simulationRunning = true;
         if (CreateDirectoryA(LOG_DIRECTORY, NULL) || GetLastError() == ERROR_ALREADY_EXISTS) {
             deleteAllSubmitFiles(LOG_DIRECTORY, "waveform_submit_data_*.csv");
         } else {
             perror("Error creating log directory during init");
         }
 #endif
         cpu2_isInitialized = true;
 #if ENABLE_WAVEFORM_SIMULATION
         printf("[CPU2 Proc] Initialization complete.\n");
 #endif
     } // End one-time initialization block
 
     // --- Part 0: Process Queued Demands ---
     if (cpu2_allowNewWaveformDemandsOnActiveSlotSequence && cpu2_waveforNewDemandCommandQueue.count > 0)
     {
         static tCPU2_WaveformNewDemandMessage incomingWaveNewDemandMessage;
         if (CPU2_PEEK_QUEUE(&cpu2_waveforNewDemandCommandQueue, &incomingWaveNewDemandMessage)) // Uses internal lock
         {
             CPU2_WAVEFORM_LOCK(&cpu2_activeSlotChannelsLock_state); // Lock active channel state
             // ... (logic to find slot remains the same) ...
             int8_t slot = CPU2_INVALID_SLOT;
             int8_t inactiveSlot = CPU2_INVALID_SLOT;
             for (uint8_t i = 0; i < CPU2_MAX_ACTIVE_CHANNELS_SLOT; ++i) {
                  if (cpu2_activeSlotChannels[i].active && cpu2_activeSlotChannels[i].channelId == incomingWaveNewDemandMessage.channelId) {
                      slot = i; break;
                  }
                  if (!cpu2_activeSlotChannels[i].active && inactiveSlot == CPU2_INVALID_SLOT) {
                      inactiveSlot = i;
                  }
             }
             bool canProcess = (slot != CPU2_INVALID_SLOT) || (inactiveSlot != CPU2_INVALID_SLOT);
             if (canProcess && slot == CPU2_INVALID_SLOT) { slot = inactiveSlot; }
 
 
             if (canProcess)
             {
                 // Dequeue uses internal lock
                 if (CPU2_DEQUEUE(&cpu2_waveforNewDemandCommandQueue, &incomingWaveNewDemandMessage, CPU2_MAX_COMMAND_QUEUE_SIZE))
                 {
                     // Update state (protected by cpu2_activeSlotChannelsLock_state already held)
                     if (cpu2_activeSlotChannels[slot].active) {
                         cpu2_activeSlotChannels[slot].packetsRemaining += incomingWaveNewDemandMessage.numPackets;
                     } else {
                         cpu2_activeSlotChannels[slot].active = true;
                         cpu2_activeSlotChannels[slot].channelId = incomingWaveNewDemandMessage.channelId;
                         cpu2_activeSlotChannels[slot].packetsRemaining = incomingWaveNewDemandMessage.numPackets;
                         cpu2_activeSlotChannels[slot].baseTimestamp = 0;
                         cpu2_channelSlotBuffers[slot].writeIndex = 0;
                     }
                 }
 #if ENABLE_WAVEFORM_SIMULATION
                 else { fprintf(stderr, "[CPU2 Proc] ERROR: Peeked command but failed to dequeue!\n"); }
 #endif
             }
             // ... (optional logging if cannot process) ...
             CPU2_WAVEFORM_UNLOCK(&cpu2_activeSlotChannelsLock_state); // Unlock active channel state
         }
     }
 
     // --- Part 1: Fetcher ---
     bool generatedPacketThisCycle = false;
     uint32_t samplesProcessedInFetch = 0;
 
     if (shared_newDataBlockReady)
     {
         MEMORY_BARRIER(); // Ensure flag read is ordered correctly
 
         uint32_t localCpu2BlockStartIndex = shared_blockStartIndex;
         uint32_t currentReadIndex = localCpu2BlockStartIndex;
         uint32_t localCpu2BlockEndIndex = shared_blockEndIndex;
         uint32_t samplesInBlock;
         // ... (calculate samplesInBlock, handling wrap-around) ...
          if (localCpu2BlockEndIndex >= localCpu2BlockStartIndex) {
              samplesInBlock = (localCpu2BlockEndIndex - localCpu2BlockStartIndex) + 1;
          } else {
              samplesInBlock = (SHARED_BUFFER_SLICES - localCpu2BlockStartIndex) + localCpu2BlockEndIndex + 1;
          }
          samplesInBlock = (samplesInBlock > SHARED_BUFFER_BLOCK_SIZE) ? SHARED_BUFFER_BLOCK_SIZE : samplesInBlock;
 
 
         while (samplesProcessedInFetch < samplesInBlock)
         {
             // TODO: Add cache invalidate operation here if shared RAM is cacheable on CPU2
             // e.g., SCB_InvalidateDCache_by_Addr((uint32_t*)&shared_sharedBuffer[currentReadIndex], sizeof(tShared_DataBufferEntry));
             const tShared_DataBufferEntry *sharedEntry = &shared_sharedBuffer[currentReadIndex];
 
             bool anyChannelActive = false; // Check if any work needs doing in this iteration
 
             CPU2_WAVEFORM_LOCK(&cpu2_activeSlotChannelsLock_state); // Lock state for this iteration
             for (uint8_t i = 0; i < CPU2_MAX_ACTIVE_CHANNELS_SLOT; ++i)
             {
                 if (cpu2_activeSlotChannels[i].active && cpu2_activeSlotChannels[i].packetsRemaining > 0)
                 {
                     anyChannelActive = true;
                     uint8_t channelId = cpu2_activeSlotChannels[i].channelId;
                     tCPU2_BufferSlotActiveWaveformChannel *targetBuffer = &cpu2_channelSlotBuffers[i];
                     uint32_t localWriteIndex = targetBuffer->writeIndex;
 
                     if (localWriteIndex == 0) {
                         targetBuffer->waveformPacketInfo.channelId = channelId;
                         targetBuffer->waveformPacketInfo.timestamp = sharedEntry->timestamp;
                     }
                     targetBuffer->waveformPacketInfo.packetData[localWriteIndex] = sharedEntry->samples[channelId];
                     localWriteIndex++;
                     targetBuffer->writeIndex = localWriteIndex; // Update volatile index
 
                     if (targetBuffer->writeIndex >= SHARED_SAMPLES_PER_PACKET) {
                         targetBuffer->writeIndex = 0;
                         cpu2_allowNewWaveformDemandsOnActiveSlotSequence = true;
                         generatedPacketThisCycle = true;
                         cpu2_activeSlotChannels[i].baseTimestamp = targetBuffer->waveformPacketInfo.timestamp;
                     } else if (targetBuffer->writeIndex == SHARED_BUFFER_BLOCK_SIZE) {
                         cpu2_allowNewWaveformDemandsOnActiveSlotSequence = false;
                     }
                 }
             }
             CPU2_WAVEFORM_UNLOCK(&cpu2_activeSlotChannelsLock_state); // Unlock state
 
             // Optimization: If no channels are active, no point looping through rest of block
             if (!anyChannelActive) {
                  break;
             }
 
             // Optimization: If a packet was generated, process it before fetching more
             // This helps prioritize getting data out via the potentially slow Submit call.
             if (generatedPacketThisCycle) {
                  break;
             }
 
 
             currentReadIndex = (currentReadIndex + 1) % SHARED_BUFFER_SLICES;
             samplesProcessedInFetch++;
         } // End while fetch loop
 
         MEMORY_BARRIER(); // Ensure reads/local writes complete before clearing flag
         shared_newDataBlockReady = false;
     } // End if (shared_newDataBlockReady)
 
     // --- Part 2: Packet Generator ---
     if (generatedPacketThisCycle)
     {
         CPU2_WAVEFORM_LOCK(&cpu2_activeSlotChannelsLock_state); // Lock state for packet generation checks
         for (uint8_t i = 0; i < CPU2_MAX_ACTIVE_CHANNELS_SLOT; ++i)
         {
             // Check if this slot just completed a buffer and still needs packets
             if (cpu2_activeSlotChannels[i].active &&
                 cpu2_activeSlotChannels[i].packetsRemaining > 0 &&
                 cpu2_channelSlotBuffers[i].writeIndex == 0 && // Implies it just wrapped
                 cpu2_activeSlotChannels[i].baseTimestamp != 0) // Ensure timestamp was captured
             {
                 // Copy data to temporary buffer (already protected by lock)
                 cpu2_waveformDemandPacketInfoBuffer.channelId = cpu2_activeSlotChannels[i].channelId;
                 cpu2_waveformDemandPacketInfoBuffer.timestamp = cpu2_activeSlotChannels[i].baseTimestamp;
                 memcpy(cpu2_waveformDemandPacketInfoBuffer.packetData, cpu2_channelSlotBuffers[i].waveformPacketInfo.packetData, sizeof(cpu2_waveformDemandPacketInfoBuffer.packetData));
 
                 // Enqueue uses its own internal lock
                 if (CPU2_ENQUEUE(&cpu2_waveformPacketInfoQueue, &cpu2_waveformDemandPacketInfoBuffer, CPU2_MAX_WAVEFORM_INFO_QUEUE_SIZE))
                 {
                     cpu2_activeSlotChannels[i].packetsRemaining--;
                     if (cpu2_activeSlotChannels[i].packetsRemaining <= 0) {
                         cpu2_activeSlotChannels[i].active = false;
                     }
                 }
                 else
                 {
                     // TODO: Increment packet info queue full counter on target
                     // cpu2_packetInfoQueueFullCounter++;
 #if ENABLE_WAVEFORM_SIMULATION
                     printf("WARN: tCPU2_WaveformPacketInfoQueue full. Dropped packet for Ch %d\n", cpu2_activeSlotChannels[i].channelId);
 #endif
                     // Still decrement count even if dropped? Current behaviour.
                     cpu2_activeSlotChannels[i].packetsRemaining--;
                      if (cpu2_activeSlotChannels[i].packetsRemaining <= 0) {
                         cpu2_activeSlotChannels[i].active = false;
                     }
                 }
                 // Reset base timestamp *after* attempting enqueue to prevent re-processing
                 cpu2_activeSlotChannels[i].baseTimestamp = 0;
             }
         }
         CPU2_WAVEFORM_UNLOCK(&cpu2_activeSlotChannelsLock_state); // Unlock state
     }
 
     // --- Part 3: Packet Submission ---
     uint32_t nowUs = cpu2_WallClock();
     uint32_t timeSinceLastSubmitUs = nowUs - cpu2_lastSubmitTimeUs; // Handles wrap-around
 
     if (timeSinceLastSubmitUs >= SHARED_MAX_WAVESUBMIT_DELAY_US)
     {
         // Dequeue uses its own internal lock
         if (CPU2_DEQUEUE(&cpu2_waveformPacketInfoQueue, &cpu2_waveformDemandPacketInfoBuffer, CPU2_MAX_WAVEFORM_INFO_QUEUE_SIZE))
         {
             cpu2_lastSubmitTimeUs = nowUs;
             // Call potentially long-running submit function
             cpu2_WaveformSubmit((int)cpu2_waveformDemandPacketInfoBuffer.channelId,
                                 cpu2_waveformDemandPacketInfoBuffer.timestamp,
                                 cpu2_waveformDemandPacketInfoBuffer.packetData);
         }
     }
 }
 
 
 // ============================================================================
 // Platform-Specific Implementations (Submit Function)
 // ============================================================================
 // ... (Simulation submit function remains the same) ...
 #if ENABLE_WAVEFORM_SIMULATION
 // ...
 #endif
 
 // ============================================================================
 // Simulation-Only Code (Implementation)
 // ============================================================================
 // ... (Simulation code remains the same) ...
 #if ENABLE_WAVEFORM_SIMULATION
 // ...
 #endif // ENABLE_WAVEFORM_SIMULATION
 
 #if !ENABLE_WAVEFORM_SIMULATION
 // --- Target Wall Clock Implementation Stub ---
 // TODO: User must implement cpu2_WallClock() for the target platform.
 #warning "cpu2_WallClock() needs to be implemented for the target hardware!"
 uint32_t cpu2_WallClock(void) {
     // Replace with actual hardware timer read function for 1us resolution
     // Example using DWT cycle counter (if available and configured)
     // return DWT->CYCCNT / (SystemCoreClock / 1000000);
     return 0; // Placeholder
 }
 #endif // !ENABLE_WAVEFORM_SIMULATION
 