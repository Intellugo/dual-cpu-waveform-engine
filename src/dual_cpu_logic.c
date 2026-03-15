/**
 * @file dual_cpu_logic.c
 * @brief Dual-CPU waveform generation and processing module.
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
#define ENABLE_WAVEFORM_SIMULATION 1 // <-- SET TO 0 FOR TARGET BUILD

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
#else                   // !ENABLE_WAVEFORM_SIMULATION
// Include the appropriate header for CMSIS core intrinsics
// This might vary slightly depending on your specific toolchain/CMSIS version
#include "cmsis_core.h" // Or specific device header e.g., "stm32fxxx.h" which includes it
#endif                  // ENABLE_WAVEFORM_SIMULATION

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
#if ENABLE_WAVEFORM_SIMULATION // Simulation on Windows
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
// Simulation-Only Constants
// ============================================================================
#if ENABLE_WAVEFORM_SIMULATION
// Simulation duration based on CPU1's timestamp (100us units)
#define SHARED_SIMULATION_SAMPLE_INTERVAL_US 100 // Interval between CPU1 sample sets (microseconds)
// Approx 10 seconds
#define SIMULATION_SUBMIT_CSV_RESET_INTERVAL_TS (10 * 1000000 / SHARED_SIMULATION_SAMPLE_INTERVAL_US)
// Multiple of 10 seconds preferred
// (10 sec/file * 6 files = 60 seconds -> 60,000,000 us -> 600,000 units)
#define SHARED_SIMULATION_DURATION_TS_UNITS 600000 + (SHARED_BUFFER_BLOCK_SIZE)
#define LOG_DIRECTORY "log" // Log directory for simulation file I/O
#ifndef MAX_PATH
#define MAX_PATH 260 // Define MAX_PATH if not included
#endif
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

// Example using a hypothetical RTOS mutex type
// typedef rtos_mutex_t tCPU2_WAVEFORM_LOCK;
typedef int32_t tCPU2_WAVEFORM_LOCK; // Placeholder

/**
 * @brief Initializes a lock/mutex for the target platform.
 * @param lock_ptr Pointer to the lock object.
 * @note User must implement this.
 */
#define CPU2_WAVEFORM_LOCK_INIT(lock_ptr)                             \
    do                                                                \
    {                                                                 \
        /* TODO: Implement lock initialization for target platform */ \
        *(lock_ptr) = 0; /* Example placeholder init */               \
    } while (0)

/**
 * @brief Acquires the lock/mutex.
 * @param lock_ptr Pointer to the lock object.
 * @note User must implement this.
 */
#define CPU2_WAVEFORM_LOCK(lock_ptr)                        \
    do                                                      \
    {                                                       \
        /* TODO: Implement lock acquire for target platform \
        *(lock_ptr) = __get_PRIMASK();                      \
         __disable_irq();*/                                 \
    } while (0)

/**
 * @brief Releases the lock/mutex.
 * @param lock_ptr Pointer to the lock object.
 * @note User must implement this.
 */
#define CPU2_WAVEFORM_UNLOCK(lock_ptr)                       \
    do                                                       \
    {                                                        \
        /*  TODO: Implement lock release for target platform \
         __set_PRIMASK(*(lock_ptr));   */                    \
    } while (0)

/**
 * @brief Deletes/Deinitializes the lock/mutex.
 * @param lock_ptr Pointer to the lock object.
 * @note User must implement this if needed (some RTOSes require cleanup).
 */
#define CPU2_WAVEFORM_LOCK_DELETE(lock_ptr)                                 \
    do                                                                      \
    {                                                                       \
        /* TODO: Implement lock deletion for target platform if required */ \
    } while (0)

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
    volatile uint32_t writeIndex;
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
    tCPU2_WAVEFORM_LOCK lock; // Platform-abstracted lock
} tCPU2_WaveformDemandNewMessageCommandQueue;

/** @brief CPU2 Waveform Info Demand (Packet) Queue Structure */
typedef struct tCPU2_WaveformPacketInfoQueue
{
    tCPU2_WaveformDemandPacketInfo messages[CPU2_MAX_WAVEFORM_INFO_QUEUE_SIZE];
    int16_t head;
    int16_t tail;
    int16_t count;
    tCPU2_WAVEFORM_LOCK lock; // Platform-abstracted lock
} tCPU2_WaveformPacketInfoQueue;

// ============================================================================
// Generic CPU2 Queue Macros (Using tCPU2_WAVEFORM_LOCK)
// ============================================================================

// Initializes a queue
#define CPU2_INIT_QUEUE(queue_ptr)                   \
    do                                               \
    {                                                \
        CPU2_WAVEFORM_LOCK_INIT(&(queue_ptr)->lock); \
        (queue_ptr)->head = 0;                       \
        (queue_ptr)->tail = 0;                       \
        (queue_ptr)->count = 0;                      \
    } while (0)

// Enqueues an item into the queue
#define CPU2_ENQUEUE(queue_ptr, msg_ptr, max_size)                      \
    ({                                                                  \
        bool success = false;                                           \
        CPU2_WAVEFORM_LOCK(&(queue_ptr)->lock);                         \
        if ((queue_ptr)->count < (max_size))                            \
        {                                                               \
            (queue_ptr)->messages[(queue_ptr)->tail] = *(msg_ptr);      \
            (queue_ptr)->tail = ((queue_ptr)->tail + 1) % (max_size);   \
            (queue_ptr)->count++;                                       \
            success = true;                                             \
        }                                                               \
        else                                                            \
        {                                                               \
            /* Optional: Log queue full error */                        \
            /*#if ENABLE_WAVEFORM_SIMULATION                            \
            fprintf(stderr, "Queue %p is full\n", (void *)(queue_ptr)); \
            #endif*/                                                    \
        }                                                               \
        CPU2_WAVEFORM_UNLOCK(&(queue_ptr)->lock);                       \
        success;                                                        \
    })

// Dequeues an item from the queue
#define CPU2_DEQUEUE(queue_ptr, msg_ptr, max_size)                    \
    ({                                                                \
        bool success = false;                                         \
        CPU2_WAVEFORM_LOCK(&(queue_ptr)->lock);                       \
        if ((queue_ptr)->count > 0)                                   \
        {                                                             \
            *(msg_ptr) = (queue_ptr)->messages[(queue_ptr)->head];    \
            (queue_ptr)->head = ((queue_ptr)->head + 1) % (max_size); \
            (queue_ptr)->count--;                                     \
            success = true;                                           \
        }                                                             \
        CPU2_WAVEFORM_UNLOCK(&(queue_ptr)->lock);                     \
        success;                                                      \
    })

// Peeks at the head item without removing it
#define CPU2_PEEK_QUEUE(queue_ptr, msg_ptr)                        \
    ({                                                             \
        bool success = false;                                      \
        CPU2_WAVEFORM_LOCK(&(queue_ptr)->lock);                    \
        if ((queue_ptr)->count > 0)                                \
        {                                                          \
            *(msg_ptr) = (queue_ptr)->messages[(queue_ptr)->head]; \
            success = true;                                        \
        }                                                          \
        CPU2_WAVEFORM_UNLOCK(&(queue_ptr)->lock);                  \
        success;                                                   \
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
// These variables are used only by CPU1 functions. Ensure they are placed
// in CPU1's private memory section. 'static' helps keep them file-scoped.

/** @brief Counter for samples written by CPU1 since the last signal. */
static uint32_t __attribute__((section(".cpu1"))) cpu1_samplesWrittenSinceSignal = 0;

/** @brief The shared_buffer index where the current block being filled by CPU1 started. */
static uint32_t __attribute__((section(".cpu1"))) cpu1_currentBlockStartWriteIndex = 0;

/** @brief Flag to ensure cpu1 initialization runs only once. */
static bool __attribute__((section(".cpu1"))) cpu1_isInitialized = false;

// ============================================================================
// CPU2 Private Data Definition
// ============================================================================
// These variables are used only by CPU2 functions. Ensure they are placed
// in CPU2's private memory section.

/** @brief CPU2 local buffers for active channels slot. */
tCPU2_BufferSlotActiveWaveformChannel __attribute__((section(".cpu2"))) cpu2_channelSlotBuffers[CPU2_MAX_ACTIVE_CHANNELS_SLOT];

/** @brief New Waveform Demand Command queue instance (holds incoming Waveform New demands). */
tCPU2_WaveformDemandNewMessageCommandQueue __attribute__((section(".cpu2"))) cpu2_waveforNewDemandCommandQueue;

/** @brief Waveform Info queue instance (holds generated packets). */
tCPU2_WaveformPacketInfoQueue __attribute__((section(".cpu2"))) cpu2_waveformPacketInfoQueue;

/** @brief State tracking for the active channel processing slots. */
tCPU2_ActiveSlotChannelState __attribute__((section(".cpu2"))) cpu2_activeSlotChannels[CPU2_MAX_ACTIVE_CHANNELS_SLOT];

/** @brief Globally allocated temporary buffer for generating packets in cpu2_WaveformProcess. */
static tCPU2_WaveformDemandPacketInfo __attribute__((section(".cpu2"))) cpu2_waveformDemandPacketInfoBuffer;

/** @brief Lock protecting access to the cpu2_activeSlotChannels array. */
tCPU2_WAVEFORM_LOCK __attribute__((section(".cpu2"))) cpu2_activeSlotChannelsLock;

/**
 * @brief Flag controlling CPU2's acceptance of new waveform demands on the
 * active slots sequence (throttling). When a specific RAM buffer is filled
 * to a certain block, new demands on active slot sequence buffer might be
 * temporarily blocked for a period before this flag is re-enabled.
 */
static bool __attribute__((section(".cpu2"))) cpu2_allowNewWaveformDemandsOnActiveSlotSequence = true;

/** @brief Timestamp (us) of the last call to cpu2_WaveformSubmit. */
static uint32_t __attribute__((section(".cpu2"))) cpu2_lastSubmitTimeUs = 0;

/** @brief Flag to ensure cpu2 initialization runs only once. */
static bool __attribute__((section(".cpu2"))) cpu2_isInitialized = false;

// ============================================================================
// Simulation-Only Data Definition
// ============================================================================

#if ENABLE_WAVEFORM_SIMULATION
/** @brief Lock for file access during simulation submission. */
static tCPU2_WAVEFORM_LOCK sim_submitCsvLock;
/** @brief File pointer for the current simulation output CSV. */
static FILE *sim_currentSubmitFile = NULL;
/** @brief Filename buffer for the current simulation output CSV. */
static char sim_currentSubmitFilename[MAX_PATH] = "";
/** @brief Timestamp tracking for simulation CSV file segmentation. */
static uint32_t sim_currentSegmentStartTime = 0;
/** @brief Flag for handling the very first simulation submission. */
static bool sim_isFirstSubmitEver = true;
/** @brief Latest timestamp generated by CPU1 simulation thread. */
static volatile uint32_t sim_latestCpu1Timestamp = 0; // Shared between sim threads
/** @brief Simulation running flag */
static bool sim_simulationRunning = true; // Control flag for threads
#endif                                    // ENABLE_WAVEFORM_SIMULATION

// ============================================================================
// Public API Function Prototypes
// ============================================================================

/**
 * @brief Called by CPU1 with new sample data every 100us.
 *
 * @param aTimestamp Timestamp counter from CPU1.
 * @param aSamplesP Pointer to an array of 32 float samples.
 */
void cpu1_NewSamples(uint32_t aTimestamp, float *aSamplesP);

/**
 * @brief Called (e.g., by external interface) to request waveform packets for a channel on CPU2.
 *
 * @param aChannelNum Channel ID (0-31).
 * @param aNumberOfPackets Number of 500-sample packets requested.
 */
void cpu2_WaveformNewDemand(int aChannelNum, int aNumberOfPackets);

/**
 * @brief Main processing function for CPU2. Must be called periodically (100us-2ms).
 * Handles initialization on first call, command processing, data fetching,
 * packet generation, and submission.
 */
void cpu2_WaveformProcess(void);

/**
 * @brief Delivers a generated waveform packet to the outside environment.
 * @note This function should handle the actual data transmission (e.g., SPI, CAN, Ethernet).
 *       It might block or take considerable time.
 *
 * @param aChannelNum Channel ID (0-31).
 * @param aTimestamp0 Timestamp of the first sample in the packet.
 * @param aPacketP Pointer to the 500 float samples.
 */
void cpu2_WaveformSubmit(int aChannelNum, uint32_t aTimestamp0, float *aPacketP);

/**
 * @brief Returns a microsecond timestamp from CPU2's perspective.
 * @return uint32_t Microsecond counter value.
 */
uint32_t cpu2_WallClock(void);

// ============================================================================
// Simulation-Only Function Prototypes
// ============================================================================
#if ENABLE_WAVEFORM_SIMULATION
void deleteAllSubmitFiles(const char *directory, const char *filePattern);
void writeSubmitCsvHeader(FILE *file);
static DWORD WINAPI Cpu1SimulatorThreadProc(LPVOID lpParam);
static DWORD WINAPI DemandSimulatorThreadProc(LPVOID lpParam);
static void generate_identifiable_waveform(uint32_t timestamp, float *samples);

#endif // ENABLE_WAVEFORM_SIMULATION

// ============================================================================
// CPU1 Implementation
// ============================================================================

/**
 * @brief Called by CPU1 with new sample data. Writes to shared buffer and signals CPU2.
 */
void cpu1_NewSamples(uint32_t aTimestamp, float *aSamplesP)
{
    // --- One-Time Initialization ---
    if (!cpu1_isInitialized)
    {
#if ENABLE_WAVEFORM_SIMULATION
        printf("[CPU1 Proc] Performing one-time initialization...\n");
#endif
        // Initialize CPU1 State Variables
        cpu1_samplesWrittenSinceSignal = 0;
        cpu1_currentBlockStartWriteIndex = 0;

        // Initialize Shared Memory Control Variables
        // Assumptions:
        // 1. CPU1 initializes the system *before* CPU2 starts processing data.
        shared_writeIndex = 0;
        shared_newDataBlockReady = false;
        shared_blockStartIndex = 0;
        shared_blockEndIndex = 0;

        cpu1_isInitialized = true;
#if ENABLE_WAVEFORM_SIMULATION
        printf("[CPU1 Proc] Initialization complete.\n");
#endif
    }

    uint32_t currentWriteIndex = shared_writeIndex; // Read volatile once

    // TODO: Add cache clean operation here if shared RAM is cacheable on CPU1
    // e.g., SCB_CleanDCache_by_Addr((uint32_t*)&shared_sharedBuffer[currentWriteIndex], sizeof(tShared_DataBufferEntry));
    shared_sharedBuffer[currentWriteIndex].timestamp = aTimestamp;

    memcpy(shared_sharedBuffer[currentWriteIndex].samples, aSamplesP, sizeof(shared_sharedBuffer[0].samples));

    // TODO: Add cache clean operation here if memcpy doesn't handle it and shared RAM is cacheable
    // e.g., SCB_CleanDCache_by_Addr((uint32_t*)&shared_sharedBuffer[currentWriteIndex], sizeof(tShared_DataBufferEntry));

    // Increment local block counter
    cpu1_samplesWrittenSinceSignal++;

    // Check if a block is ready to signal
    if (cpu1_samplesWrittenSinceSignal >= SHARED_BUFFER_BLOCK_SIZE)
    {
        // Set block indices for CPU2
        shared_blockStartIndex = cpu1_currentBlockStartWriteIndex;
        shared_blockEndIndex = currentWriteIndex;

        // Memory barrier before signaling: Ensures data and index writes
        // are completed and visible before the flag is set.
        MEMORY_BARRIER(); // <--- Uses __DSB() on target

        // Signal CPU2
        shared_newDataBlockReady = true;

        // Reset for next block
        cpu1_samplesWrittenSinceSignal = 0;
        uint32_t nextWriteIndexAfterSignal = (currentWriteIndex + 1) % SHARED_BUFFER_SLICES;
        cpu1_currentBlockStartWriteIndex = nextWriteIndexAfterSignal;
    }

    // Calculate next write index for CPU1
    uint32_t nextWriteIndex = (currentWriteIndex + 1) % SHARED_BUFFER_SLICES;

    // Memory barrier before signaling: Ensures data and index writes
    // are completed and visible before the flag is set.
    MEMORY_BARRIER(); // <--- Uses __DSB() on target

    // Update shared index for CPU2
    shared_writeIndex = nextWriteIndex;
}

// ============================================================================
// CPU2 Implementation
// ============================================================================

/**
 * @brief Queues a new waveform demand request. Called externally or by simulation.
 */
void cpu2_WaveformNewDemand(int aChannelNum, int aNumberOfPackets)
{
    // Basic input validation
    if (aChannelNum < 0 || aChannelNum >= SHARED_NUM_CHANNELS || aNumberOfPackets <= 0)
    {
#if ENABLE_WAVEFORM_SIMULATION
        fprintf(stderr, "[DemandQueue] Invalid arguments for cpu2_WaveformNewDemand: Ch=%d, Packets=%d\n", aChannelNum, aNumberOfPackets);
#endif
    }
    // IMPORTANT: Check if initialized before attempting to use queues/locks
    // This prevents crashes if demands arrive before the first cpu2_WaveformProcess call.
    else if (cpu2_isInitialized)
    {
        // Create the command message
        static tCPU2_WaveformNewDemandMessage msg;
        msg.channelId = (uint8_t)aChannelNum;
        msg.numPackets = (uint32_t)aNumberOfPackets;

        // Try to enqueue the command
        if (!CPU2_ENQUEUE(&cpu2_waveforNewDemandCommandQueue, &msg, CPU2_MAX_COMMAND_QUEUE_SIZE))
        {
#if ENABLE_WAVEFORM_SIMULATION
            // CPU2_ENQUEUE macro already prints basic error if queue full
            fprintf(stderr, "[DemandQueue] Failed to queue demand for Ch %d (Queue full?).\n", aChannelNum);
#endif
            // TODO: Add more robust handling for queue full on target if needed
        }
    }
    else
    {
        // cpu2_isInitialized not true
#if ENABLE_WAVEFORM_SIMULATION
        fprintf(stderr, "[DemandQueue] Warning: Demand received before system initialized. Dropping demand for Ch %d.\n", aChannelNum);
#endif
        // TODO: Decide target behavior
        // Dropping is the simplest for now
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
        // Initialize CPU2 Queues
        CPU2_INIT_QUEUE(&cpu2_waveforNewDemandCommandQueue);
        CPU2_INIT_QUEUE(&cpu2_waveformPacketInfoQueue);

        // Initialize CPU2 Active Channel State & Lock
        CPU2_WAVEFORM_LOCK_INIT(&cpu2_activeSlotChannelsLock);
        CPU2_WAVEFORM_LOCK(&cpu2_activeSlotChannelsLock);
        for (uint8_t i = 0; i < CPU2_MAX_ACTIVE_CHANNELS_SLOT; ++i)
        {
            cpu2_activeSlotChannels[i].active = false;
            cpu2_activeSlotChannels[i].packetsRemaining = 0;
            cpu2_activeSlotChannels[i].baseTimestamp = 0;
            cpu2_channelSlotBuffers[i].writeIndex = 0; // Clear local buffer index
            cpu2_channelSlotBuffers[i].waveformPacketInfo.timestamp = 0;
        }
        CPU2_WAVEFORM_UNLOCK(&cpu2_activeSlotChannelsLock);

        // Initialize CPU2 State Variables
        cpu2_allowNewWaveformDemandsOnActiveSlotSequence = true;
        cpu2_lastSubmitTimeUs = 0; // Use 0 to allow immediate first submit.

        // --- Simulation-Specific Initialization ---
#if ENABLE_WAVEFORM_SIMULATION
        // Initialize simulation-specific locks
        CPU2_WAVEFORM_LOCK_INIT(&sim_submitCsvLock);

        // Initialize simulation-specific file handling state
        sim_isFirstSubmitEver = true;
        sim_currentSubmitFile = NULL;
        sim_currentSegmentStartTime = 0;
        sim_currentSubmitFilename[0] = '\0';
        sim_latestCpu1Timestamp = 0;  // Initialize shared timestamp
        sim_simulationRunning = true; // Ensure flag is set at init

        // Delete old simulation output files
        if (CreateDirectoryA(LOG_DIRECTORY, NULL) || GetLastError() == ERROR_ALREADY_EXISTS)
        {
            deleteAllSubmitFiles(LOG_DIRECTORY, "waveform_submit_data_*.csv");
        }
        else
        {
            perror("Error creating log directory during init");
        }
#endif // ENABLE_WAVEFORM_SIMULATION

        cpu2_isInitialized = true;
#if ENABLE_WAVEFORM_SIMULATION
        printf("[CPU2 Proc] Initialization complete.\n");
#endif
    } // End one-time initialization block

    // --- Part 0: Process Queued Demands ---
    // Only peek if throttling allows and queue might have items
    if (cpu2_allowNewWaveformDemandsOnActiveSlotSequence && cpu2_waveforNewDemandCommandQueue.count > 0)
    {
        static tCPU2_WaveformNewDemandMessage incomingWaveNewDemandMessage;

        if (CPU2_PEEK_QUEUE(&cpu2_waveforNewDemandCommandQueue, &incomingWaveNewDemandMessage))
        {
            CPU2_WAVEFORM_LOCK(&cpu2_activeSlotChannelsLock);

            int8_t slot = CPU2_INVALID_SLOT;
            int8_t inactiveSlot = CPU2_INVALID_SLOT;
            for (uint8_t i = 0; i < CPU2_MAX_ACTIVE_CHANNELS_SLOT; ++i)
            {
                if (cpu2_activeSlotChannels[i].active && cpu2_activeSlotChannels[i].channelId == incomingWaveNewDemandMessage.channelId)
                {
                    slot = i;
                    break;
                }
                if (!cpu2_activeSlotChannels[i].active && inactiveSlot == CPU2_INVALID_SLOT)
                {
                    inactiveSlot = i;
                }
            }

            bool canProcess = (slot != CPU2_INVALID_SLOT) || (inactiveSlot != CPU2_INVALID_SLOT);
            if (canProcess && slot == CPU2_INVALID_SLOT)
            {
                slot = inactiveSlot; // Use the found inactive slot
            }

            if (canProcess)
            {
                // Dequeue permanently now that we know we can process it
                if (CPU2_DEQUEUE(&cpu2_waveforNewDemandCommandQueue, &incomingWaveNewDemandMessage, CPU2_MAX_COMMAND_QUEUE_SIZE))
                {
                    if (cpu2_activeSlotChannels[slot].active)
                    { // Update existing
                        cpu2_activeSlotChannels[slot].packetsRemaining += incomingWaveNewDemandMessage.numPackets;
                    }
                    else
                    { // Activate new
                        cpu2_activeSlotChannels[slot].active = true;
                        cpu2_activeSlotChannels[slot].channelId = incomingWaveNewDemandMessage.channelId;
                        cpu2_activeSlotChannels[slot].packetsRemaining = incomingWaveNewDemandMessage.numPackets;
                        cpu2_activeSlotChannels[slot].baseTimestamp = 0; // Reset timestamp
                        cpu2_channelSlotBuffers[slot].writeIndex = 0;    // Reset local buffer index
                    }
                }
#if ENABLE_WAVEFORM_SIMULATION
                else
                {
                    // Should not happen if peek succeeded, but log defensively
                    fprintf(stderr, "[CPU2 Proc] ERROR: Peeked command but failed to dequeue!\n");
                }
#endif
            }
#if ENABLE_WAVEFORM_SIMULATION
            else
            {
                // Optional logging for simulation when blocked by slots
                if (slot == CPU2_INVALID_SLOT && inactiveSlot == CPU2_INVALID_SLOT)
                {
                    // Only log if it was actually blocked by slots, not just throttling
                    // printf("[CPU2 Proc] Cannot process demand for Ch %d: All %d slots busy.\n",
                    //       incomingWaveNewDemandMessage.channelId, CPU2_MAX_ACTIVE_CHANNELS_SLOT);
                }
            }
#endif
            CPU2_WAVEFORM_UNLOCK(&cpu2_activeSlotChannelsLock);
        } // End if CPU2_PEEK_QUEUE
    } // End if (throttling allows and queue not empty)

    // --- Part 1: Fetcher ---
    bool generatedPacketThisCycle = false;
    uint32_t samplesProcessedInFetch = 0;

    if (shared_newDataBlockReady)
    {
        // Memory barrier after reading flag: Ensures that subsequent reads
        // of indices and data happen *after* observing the flag is true,
        // reflecting the state guaranteed by CPU1's barrier.
        MEMORY_BARRIER(); // <--- Uses __DSB() on target

        uint32_t localCpu2BlockStartIndex = shared_blockStartIndex;
        uint32_t currentReadIndex = localCpu2BlockStartIndex;
        uint32_t localSharedWriteIndex = shared_writeIndex; // Read volatile write index once for loop limit

        // Fetch loop: Process exactly SHARED_BUFFER_BLOCK_SIZE samples if available
        // Need careful loop condition to handle wrap-around correctly
        // Read up to the block end index indicated by CPU1
        uint32_t localCpu2BlockEndIndex = shared_blockEndIndex;
        uint32_t samplesInBlock;

        if (localCpu2BlockEndIndex >= localCpu2BlockStartIndex)
        {
            samplesInBlock = (localCpu2BlockEndIndex - localCpu2BlockStartIndex) + 1;
        }
        else // Wrap around case
        {
            samplesInBlock = (SHARED_BUFFER_SLICES - localCpu2BlockStartIndex) + localCpu2BlockEndIndex + 1;
        }
        // Safety check: Don't process more samples than requested block size indicates
        // This might happen if cpu1_NewSamples logic has issues, but also prevents infinite loops
        samplesInBlock = (samplesInBlock > SHARED_BUFFER_BLOCK_SIZE) ? SHARED_BUFFER_BLOCK_SIZE : samplesInBlock;

        while (samplesProcessedInFetch < samplesInBlock) // Process the signaled block
        {
            // ... (reading sharedEntry, processing loop for active channels in current slot sequence) ...
            // TODO: Add cache invalidate operation here if shared RAM is cacheable on CPU2
            // e.g., SCB_InvalidateDCache_by_Addr((uint32_t*)&shared_sharedBuffer[currentReadIndex], sizeof(tShared_DataBufferEntry));

            const tShared_DataBufferEntry *sharedEntry = &shared_sharedBuffer[currentReadIndex];
            bool anyChannelActive = false;

            CPU2_WAVEFORM_LOCK(&cpu2_activeSlotChannelsLock);

            for (uint8_t i = 0; i < CPU2_MAX_ACTIVE_CHANNELS_SLOT; ++i)
            {
                if (cpu2_activeSlotChannels[i].active && cpu2_activeSlotChannels[i].packetsRemaining > 0)
                {
                    anyChannelActive = true;
                    // Only process for active channels needing data
                    uint8_t channelId = cpu2_activeSlotChannels[i].channelId;
                    tCPU2_BufferSlotActiveWaveformChannel *targetBuffer = &cpu2_channelSlotBuffers[i];
                    uint32_t localWriteIndex = targetBuffer->writeIndex; // Read volatile once

                    // Write timestamp only at the start of the local buffer filling cycle
                    if (localWriteIndex == 0)
                    {
                        targetBuffer->waveformPacketInfo.channelId = channelId;
                        targetBuffer->waveformPacketInfo.timestamp = sharedEntry->timestamp;
                    }
                    // Write sample data
                    targetBuffer->waveformPacketInfo.packetData[localWriteIndex] = sharedEntry->samples[channelId];

                    // Advance local write index
                    localWriteIndex++;                          // Increment copy first
                    targetBuffer->writeIndex = localWriteIndex; // Write back volatile

                    // Check if local buffer is full (packet ready)
                    if (targetBuffer->writeIndex >= SHARED_SAMPLES_PER_PACKET)
                    {
                        targetBuffer->writeIndex = 0;                                                          // Wrap index for next packet
                        cpu2_allowNewWaveformDemandsOnActiveSlotSequence = true;                               // Re-allow demands
                        generatedPacketThisCycle = true;                                                       // Signal packet generation step
                        cpu2_activeSlotChannels[i].baseTimestamp = targetBuffer->waveformPacketInfo.timestamp; // Capture timestamp
                    }
                    // Check if throttling threshold reached (mid-packet)
                    // Throttle when local buffer half full == SHARED_BUFFER_BLOCK_SIZE (250)
                    else if (targetBuffer->writeIndex == SHARED_BUFFER_BLOCK_SIZE)
                    {
                        cpu2_allowNewWaveformDemandsOnActiveSlotSequence = false;
                    }
                }
            } // End for loop over active channels

            CPU2_WAVEFORM_UNLOCK(&cpu2_activeSlotChannelsLock);

            if (!anyChannelActive || generatedPacketThisCycle)
            {
                // Break to prevent unnecessary looping clogging
                break;
            }

            // Advance shared buffer read index
            currentReadIndex = (currentReadIndex + 1) % SHARED_BUFFER_SLICES;
            samplesProcessedInFetch++;
        } // End while fetch loop

        // Memory barrier before clearing flag: Ensures all reads from the
        // shared buffer block and potential writes to local CPU2 buffers
        // are completed before signaling CPU1 it can reuse the block.
        MEMORY_BARRIER(); // <--- Uses __DSB() on target

        shared_newDataBlockReady = false; // Reset the flag

    } // End if (shared_newDataBlockReady)

    // --- Part 2: Packet Generator ---
    // Generate packets for *all* channels that completed buffering in this cycle
    if (generatedPacketThisCycle)
    {
        CPU2_WAVEFORM_LOCK(&cpu2_activeSlotChannelsLock);
        for (uint8_t i = 0; i < CPU2_MAX_ACTIVE_CHANNELS_SLOT; ++i)
        {
            // Check if this slot just completed a buffer (writeIndex wrapped to 0)
            // And ensure it was active and still needs packets
            if (cpu2_activeSlotChannels[i].active &&
                cpu2_activeSlotChannels[i].packetsRemaining > 0 &&
                cpu2_channelSlotBuffers[i].writeIndex == 0) // This check implies it just wrapped
            {
                cpu2_waveformDemandPacketInfoBuffer.channelId = cpu2_activeSlotChannels[i].channelId;
                cpu2_waveformDemandPacketInfoBuffer.timestamp = cpu2_activeSlotChannels[i].baseTimestamp; // Use captured timestamp
                memcpy(cpu2_waveformDemandPacketInfoBuffer.packetData, cpu2_channelSlotBuffers[i].waveformPacketInfo.packetData, sizeof(cpu2_waveformDemandPacketInfoBuffer.packetData));

                if (CPU2_ENQUEUE(&cpu2_waveformPacketInfoQueue, &cpu2_waveformDemandPacketInfoBuffer, CPU2_MAX_WAVEFORM_INFO_QUEUE_SIZE))
                {
                    cpu2_activeSlotChannels[i].packetsRemaining--;
#if ENABLE_WAVEFORM_SIMULATION // Optional detailed logging
                               // printf("GENERATED & Queued packet for Ch %d (Slot %d), Start TS: %u (%d remaining)\n",
                               //        cpu2_waveformDemandPacketInfoBuffer.channelId, i, cpu2_waveformDemandPacketInfoBuffer.timestamp,
                               //        cpu2_activeSlotChannels[i].packetsRemaining);
#endif
                    // Check if channel is now finished
                    if (cpu2_activeSlotChannels[i].packetsRemaining <= 0)
                    {
                        cpu2_activeSlotChannels[i].active = false; // Deactivate channel
#if ENABLE_WAVEFORM_SIMULATION
// printf("[CPU2 Proc] Deactivated Ch %d (Slot %d) - finished.\n", cpu2_waveformDemandPacketInfoBuffer.channelId, i);
#endif
                    }
                }
                else
                { // Enqueue failed (queue full)
#if ENABLE_WAVEFORM_SIMULATION
                    printf("WARN: tCPU2_WaveformPacketInfoQueue full. Dropped packet for Ch %d\n", cpu2_activeSlotChannels[i].channelId);
#endif
                    // Packet lost! Decide how to handle. Currently, we still decrement remaining count.
                    // If dropped, we likely lose continuity guarantee. Consider alternatives?
                    cpu2_activeSlotChannels[i].packetsRemaining--;
                    if (cpu2_activeSlotChannels[i].packetsRemaining <= 0)
                    {
                        cpu2_activeSlotChannels[i].active = false;
                    }
                }
                // Reset base timestamp after processing this packet generation cycle for the slot
                // Prevents accidentally regenerating if cpu2_WaveformProcess runs again
                // before new data arrives to fill the buffer again.
                cpu2_activeSlotChannels[i].baseTimestamp = 0;

            } // End if check for packet ready condition
        } // End for loop over active channels
        CPU2_WAVEFORM_UNLOCK(&cpu2_activeSlotChannelsLock);
    } // End if generatedPacketThisCycle

    // --- Part 3: Packet Submission ---
    uint32_t nowUs = cpu2_WallClock();
    uint32_t timeSinceLastSubmitUs;

    // Calculate time difference using standard unsigned arithmetic.
    // This correctly handles wrap-around as long as the actual
    // difference is less than 2^31 (~2147 seconds).
    timeSinceLastSubmitUs = nowUs - cpu2_lastSubmitTimeUs;

    if (timeSinceLastSubmitUs >= SHARED_MAX_WAVESUBMIT_DELAY_US)
    {
        if (CPU2_DEQUEUE(&cpu2_waveformPacketInfoQueue, &cpu2_waveformDemandPacketInfoBuffer, CPU2_MAX_WAVEFORM_INFO_QUEUE_SIZE))
        {
            // Update time *before* potentially long call, using the current 32-bit time
            cpu2_lastSubmitTimeUs = nowUs; // Store the 32-bit time

            cpu2_WaveformSubmit((int)cpu2_waveformDemandPacketInfoBuffer.channelId,
                                cpu2_waveformDemandPacketInfoBuffer.timestamp,
                                cpu2_waveformDemandPacketInfoBuffer.packetData);
        }
    }
    // else: Submission skipped due to timing restriction
}

// ============================================================================
// Platform-Specific Implementations (Submit Function)
// ============================================================================

#if ENABLE_WAVEFORM_SIMULATION
/**
 * @brief Simulation implementation of waveform submission (writes to CSV files).
 */
void cpu2_WaveformSubmit(int aChannelNum, uint32_t aTimestamp0, float *aPacketP)
{
    // --- Buffer for efficient formatting ---
    // Make buffer static to avoid large stack allocation if cpu2_WaveformProcess is called rapidly
    static char line_buffer[16384]; // Adjust size if needed
    char *bufPtr = line_buffer;
    int32_t remainingSize = sizeof(line_buffer);
    int32_t writtenLen;
    bool needsNewFile = false;

    // --- File Access Synchronization ---
    CPU2_WAVEFORM_LOCK(&sim_submitCsvLock); // Lock simulation file state

    // --- Determine if a new file segment is needed ---
    if (sim_isFirstSubmitEver)
    {
        needsNewFile = true;
        sim_currentSegmentStartTime = aTimestamp0;
        sim_isFirstSubmitEver = false;
    }
    else
    {
        // Handle timestamp wrap-around safely
        uint32_t diff = (aTimestamp0 >= sim_currentSegmentStartTime)
                            ? (aTimestamp0 - sim_currentSegmentStartTime)
                            : ((0xFFFFFFFF - sim_currentSegmentStartTime) + aTimestamp0 + 1);
        if (diff >= SIMULATION_SUBMIT_CSV_RESET_INTERVAL_TS)
        {
            needsNewFile = true;
            sim_currentSegmentStartTime = aTimestamp0;
        }
    }

    // --- Create New File if Needed ---
    if (needsNewFile)
    {
        if (sim_currentSubmitFile != NULL)
        {
            fclose(sim_currentSubmitFile);
            sim_currentSubmitFile = NULL;
        }
        StringCchPrintfA(sim_currentSubmitFilename, MAX_PATH, "%s\\waveform_submit_data_%u.csv", LOG_DIRECTORY, sim_currentSegmentStartTime);
        sim_currentSubmitFile = fopen(sim_currentSubmitFilename, "w"); // Use "w" for new file
        if (sim_currentSubmitFile == NULL)
        {
            perror("[SubmitCSV] CRITICAL ERROR: Failed to open new submit CSV file");
            fprintf(stderr, "   Filename attempted: %s\n", sim_currentSubmitFilename);
            CPU2_WAVEFORM_UNLOCK(&sim_submitCsvLock);
            return; // Avoid proceeding without a file handle
        }
        writeSubmitCsvHeader(sim_currentSubmitFile); // Write header to the new file
    }

    // --- Write Data Row (if file is open) ---
    if (sim_currentSubmitFile != NULL)
    {
        // Format line into buffer
        writtenLen = snprintf(bufPtr, remainingSize, "%d,%u", aChannelNum, aTimestamp0);
        if (writtenLen < 0 || writtenLen >= remainingSize)
            goto format_error;
        bufPtr += writtenLen;
        remainingSize -= writtenLen;

        for (uint16_t i = 0; i < SHARED_SAMPLES_PER_PACKET; ++i)
        {
            // Using %.4f for slightly smaller file size than %.6f
            writtenLen = snprintf(bufPtr, remainingSize, ",%.4f", aPacketP[i]);
            if (writtenLen < 0 || writtenLen >= remainingSize)
                goto format_error;
            bufPtr += writtenLen;
            remainingSize -= writtenLen;
        }

        // Add newline if space allows
        if (remainingSize > 1)
        {
            *bufPtr++ = '\n';
            *bufPtr = '\0';
        }
        else
            goto format_error;

        // Write the formatted line to the file
        if (fputs(line_buffer, sim_currentSubmitFile) == EOF)
        {
            perror("[SubmitCSV] Error writing buffered data row");
            // Consider closing/reopening the file or other error handling
        }
        fflush(sim_currentSubmitFile); // ensure data is written out
    }
    else
    {
        // This should ideally not happen if the file opening logic is correct
        fprintf(stderr, "[SubmitCSV] Error: sim_currentSubmitFile is NULL when writing data row.\n");
    }

    goto success_exit; // Skip error print

format_error:
    fprintf(stderr, "[SubmitCSV] Error: Buffer overflow during formatting data row.\n");

success_exit:
    CPU2_WAVEFORM_UNLOCK(&sim_submitCsvLock); // Release simulation file lock
}
#endif // ENABLE_WAVEFORM_SIMULATION (Submit function implementation)

// ============================================================================
// Simulation-Only Code (Implementation)
// ============================================================================
#if ENABLE_WAVEFORM_SIMULATION

// --- Simulation Includes/Defines (already handled at top) ---
#ifndef M_PI // Ensure PI is defined for simulation math
#define M_PI 3.14159265358979323846
#endif

// --- Simulation Helper Functions ---

/** @brief Generates identifiable waveform data for simulation purposes. */
static void generate_identifiable_waveform(uint32_t timestamp, float *samples)
{
    double timeSec = (double)timestamp * SHARED_SIMULATION_SAMPLE_INTERVAL_US / 1000000.0;
    for (uint8_t i = 0; i < SHARED_NUM_CHANNELS; ++i)
    {
        double frequency = (double)(i + 1) * 1.0; // Simple frequency pattern
        double amplitude = (double)(i + 1) * 0.1; // Simple amplitude pattern
        double phase = (double)i * (M_PI / 8.0);
        samples[i] = (float)(amplitude * sin(2.0 * M_PI * frequency * timeSec + phase));
    }
}

/** @brief Deletes simulation output files matching a pattern. */
void deleteAllSubmitFiles(const char *directory, const char *filePattern)
{
    WIN32_FIND_DATAA findFileData;
    HANDLE hFind = INVALID_HANDLE_VALUE;
    char searchPath[MAX_PATH];
    char fullPath[MAX_PATH];

    // Create the search path (e.g., "log\waveform_submit_data_*.csv")
    StringCchPrintfA(searchPath, MAX_PATH, "%s\\%s", directory, filePattern);
    hFind = FindFirstFileA(searchPath, &findFileData);

    if (hFind == INVALID_HANDLE_VALUE)
    {
        if (GetLastError() != ERROR_FILE_NOT_FOUND)
        {
            printf("Error finding files to delete: %lu\n", GetLastError());
        }
        return; // No files found or error
    }
    // Delete found files
    do
    {
        StringCchPrintfA(fullPath, MAX_PATH, "%s\\%s", directory, findFileData.cFileName);
        if (!DeleteFileA(fullPath))
        {
            printf("Error deleting simulation file %s: %lu\n", fullPath, GetLastError());
        }
    } while (FindNextFileA(hFind, &findFileData) != 0);
    FindClose(hFind);
}

/** @brief Writes the CSV header to the simulation submit file. */
void writeSubmitCsvHeader(FILE *file)
{
    if (file != NULL)
    {
        fprintf(file, "ChannelID,Timestamp");
        for (uint16_t i = 0; i < SHARED_SAMPLES_PER_PACKET; ++i)
        {
            fprintf(file, ",Sample_%d", i);
        }
        fprintf(file, "\n");
        fflush(file); // Ensure header is written immediately
    }
}

// --- Simulation Threads ---

/** @brief Simulates CPU1 generating samples at regular intervals. */
static DWORD WINAPI Cpu1SimulatorThreadProc(LPVOID lpParam)
{
    (void)lpParam;

    uint32_t timestamp100usCnt = 0;
    float currentSamples[SHARED_NUM_CHANNELS]; // Use const variable
    LARGE_INTEGER freq, start, now;
    QueryPerformanceFrequency(&freq);
    QueryPerformanceCounter(&start);
    uint64_t lastTickUs = 0;

    printf("[CPU1 Sim] Thread Started.\n");
    while (sim_simulationRunning)
    {
        // Generate sample data
        generate_identifiable_waveform(timestamp100usCnt, currentSamples);
        // Call the core CPU1 function
        cpu1_NewSamples(timestamp100usCnt, currentSamples);
        timestamp100usCnt++;

        // Update shared timestamp for main loop check
        sim_latestCpu1Timestamp = timestamp100usCnt;

        // Precise wait loop to simulate 100us interval
        uint64_t targetElapsedUs = lastTickUs + SHARED_SIMULATION_SAMPLE_INTERVAL_US;
        do
        {
            QueryPerformanceCounter(&now);
            // Use the frequency obtained at the start of this thread
            uint64_t currentElapsedUs = (now.QuadPart - start.QuadPart) * 1000000ULL / freq.QuadPart;
            if (currentElapsedUs >= targetElapsedUs)
            {
                // Calculate drift/actual time passed if needed for debugging
                // uint64_t actual_interval = currentElapsedUs - lastTickUs;
                lastTickUs = currentElapsedUs;
                break;
            }
            // Yield CPU to avoid busy-waiting excessively
            // Sleep(0) yields to other threads ready to run
            Sleep(0);
        } while (sim_simulationRunning); // Check flag inside timing loop
    }
    printf("[CPU1 Sim] Thread Exiting. Final Timestamp: %u\n", timestamp100usCnt);
    return 0;
}

/** @brief Simulates external system demanding waveforms. */
static DWORD WINAPI DemandSimulatorThreadProc(LPVOID lpParam)
{
    (void)lpParam;

    printf("[DemandSim] Thread Started.\n");
    uint32_t packetsToRequest = 1; // Request just one packet per demand

    // Wait briefly to ensure CPU1 and CPU2 likely runs init first in simulation
    Sleep(2);

    while (sim_simulationRunning)
    {
        // Simulate demands for the first N channels in a burst
        for (uint8_t ch = 0; ch < CPU2_MAX_ACTIVE_CHANNELS_SLOT; ++ch)
        {
            cpu2_WaveformNewDemand((int)ch, (int)packetsToRequest);
        }
        // Wait before sending the next burst of demands
        Sleep(25); // e.g., wait 25ms
    }

    printf("[DemandSim] Thread Exiting.\n");
    return 0;
}

// --- Main Simulation Entry Point ---
int32_t main()
{
    printf("Waveform Task Simulation Starting...\n");

    QueryPerformanceFrequency(&sim_perfFreq);

    // Start Simulation Threads
    HANDLE hCpu1Thread = CreateThread(NULL, 0, Cpu1SimulatorThreadProc, NULL, 0, NULL);
    HANDLE hDemandSimThread = CreateThread(NULL, 0, DemandSimulatorThreadProc, NULL, 0, NULL);

    if (hCpu1Thread == NULL || hDemandSimThread == NULL)
    {
        fprintf(stderr, "FATAL: Failed to create simulation threads: %ld\n", GetLastError());
        sim_simulationRunning = false; // Signal threads to stop if any started
        if (hCpu1Thread)
            CloseHandle(hCpu1Thread);
        if (hDemandSimThread)
            CloseHandle(hDemandSimThread);

        // Locks might not be initialized if init didn't run
        if (cpu2_isInitialized)
        { // Only delete locks if init have run
            CPU2_WAVEFORM_LOCK_DELETE(&cpu2_waveforNewDemandCommandQueue.lock);
            CPU2_WAVEFORM_LOCK_DELETE(&cpu2_waveformPacketInfoQueue.lock);
            CPU2_WAVEFORM_LOCK_DELETE(&cpu2_activeSlotChannelsLock);
#if ENABLE_WAVEFORM_SIMULATION
            CPU2_WAVEFORM_LOCK_DELETE(&sim_submitCsvLock);
#endif
        }
        return 1;
    }

    // Simulate CPU2's polling loop based on simulated timestamp
    printf("Starting CPU2 polling simulation (Target Duration: %u * 100us)...\n", SHARED_SIMULATION_DURATION_TS_UNITS);

    while (sim_simulationRunning)
    {
        // Call the core CPU2 processing function
        // The first call will trigger the internal initialization block
        cpu2_WaveformProcess();

        // Check simulation duration based on CPU1's timestamp
        if (cpu2_isInitialized && // Only check duration after init completes
            sim_latestCpu1Timestamp >= SHARED_SIMULATION_DURATION_TS_UNITS)
        {
            printf("Simulation duration reached (CPU1 Timestamp: %u >= %u).\n",
                   sim_latestCpu1Timestamp, SHARED_SIMULATION_DURATION_TS_UNITS);
            sim_simulationRunning = false; // Signal threads to stop
        }
    }

    // Wait for simulation threads to complete
    printf("Waiting for simulation threads to finish...\n");
    WaitForSingleObject(hDemandSimThread, INFINITE);
    CloseHandle(hDemandSimThread);
    WaitForSingleObject(hCpu1Thread, INFINITE);
    CloseHandle(hCpu1Thread);
    printf("Threads finished.\n");

    // Final Cleanup for Simulation Resources
#if ENABLE_WAVEFORM_SIMULATION // Only cleanup sim resources if defined
    if (cpu2_isInitialized)
    {                                           // Ensure init ran before trying to lock/close
        CPU2_WAVEFORM_LOCK(&sim_submitCsvLock); // Lock for final file close check
        if (sim_currentSubmitFile != NULL)
        {
            printf("Closing final submit file: %s\n", sim_currentSubmitFilename);
            fclose(sim_currentSubmitFile);
            sim_currentSubmitFile = NULL; // Prevent reuse
        }
        CPU2_WAVEFORM_UNLOCK(&sim_submitCsvLock);
    }
#endif

    // Delete all locks used by the system
    if (cpu2_isInitialized)
    {
        CPU2_WAVEFORM_LOCK_DELETE(&cpu2_waveforNewDemandCommandQueue.lock);
        CPU2_WAVEFORM_LOCK_DELETE(&cpu2_waveformPacketInfoQueue.lock);
        CPU2_WAVEFORM_LOCK_DELETE(&cpu2_activeSlotChannelsLock);
#if ENABLE_WAVEFORM_SIMULATION                         // Only delete sim lock if defined
        CPU2_WAVEFORM_LOCK_DELETE(&sim_submitCsvLock); // Delete simulation-specific lock
#endif
    }

    printf("Simulation finished successfully.\n");
    return 0;
}

#endif // ENABLE_WAVEFORM_SIMULATION