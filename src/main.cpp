#include <Arduino.h>
#include "arduino_freertos.h"
#include "avr/pgmspace.h"
#include "FreeRTOS.h"
#include <queue.h>
#include <semphr.h>
#include <task.h>
#include <stream_buffer.h>

// Pin definitions
#define BIOS_A18 4      // connect to PSOne BIOS A18 (pin 31 on that chip)
#define BIOS_D2  5      // connect to PSOne BIOS D2 (pin 15 on that chip)
// BIOS patch by AX pulse counting (opt-in, -DBIOS_PATCH_AX_COUNT). These Teensy
// pins go to BIOS pins that are NOT the A18 and D2 pins above (see README).
#define BIOS_AX 14      // AX line of upstream PsNee
#define BIOS_DX 15      // DX line of upstream PsNee
#define BIOS_AY 16      // second address line, only for SCPH-1000 and SCPH-3000
#define SQCK 6          // connect to PSX HC-05 SQCK pin 26 (PU-7 and early PU-8 Mechacons: pin 41)
#define SUBQ 7          // connect to PSX HC-05 SUBQ pin 24 (PU-7 and early PU-8 Mechacons: pin 39)  
#define DATA 8          // connect to point 6 in old modchip diagrams
#define GATE_WFCK 9     // connect to point 5 in old modchip diagrams

// RTOS config
#define DEBUG true                                      // Enables logger task
#define LOGGER_BUFFER_SIZE 128                          // Logger buffer size
#define LOGGER_MSG_MAX_SIZE 100                         // Maximum message size
#define MAX_TASK_NUM 20                                 // Maximum number of tasks
#define SUBQ_CAPTURE_TIMEOUT 2000                       // Timeout for SUBQ capture in microseconds (2000)
#define SUBQ_PACKET_LENGTH 12                           // Length of SUBQ packets
#define SUBQ_QUEUE_SIZE 1                               // Size of the SUBQ queue
// Hit counter, as in upstream PsNee. Good SUBQ packets add 1 to a counter and
// other packets subtract 1. At SCEX_HIT_TRIGGER the firmware injects once, then
// the count restarts at SCEX_HIT_TRIGGER - SCEX_HIT_GAP, so the next injection
// needs SCEX_HIT_GAP more good packets. It is the default. With
// -DSCEX_NO_HIT_COUNTER injection starts at the first good packet and repeats
// until SCEX_INJECTION_TIMEOUT.
#if !defined(SCEX_NO_HIT_COUNTER) && !defined(SCEX_HIT_COUNTER)
#define SCEX_HIT_COUNTER
#endif
#define SCEX_HIT_TRIGGER 10                             // Good packets before an injection (10; upstream says not above 11 on Japanese models)
#define SCEX_HIT_GAP 5                                  // Good packets between injections (4 to 8, below the trigger)
static_assert(SCEX_HIT_GAP < SCEX_HIT_TRIGGER, "SCEX_HIT_GAP must be below SCEX_HIT_TRIGGER");
#define SCEX_INJECTION_TIMEOUT 5000                     // Timeout for SCEX injection in milliseconds (5000)
#define SCEX_INJECTION_BITS_DELAY 4000                  // Bit delay for SCEX injection (3950 ~ 4100 microseconds)
#define SCEX_INJECTION_LOOP_DELAY_PU22 90               // Loop delay for PU-22+ in milliseconds (80 ~ 100)
#define SCEX_INJECTION_LOOP_DELAY_OLDCROW 72            // Loop delay for Oldcrow in milliseconds (72)
#define SCEX_INJECTION_WFCK_PULSES 30                   // PU-22+: WFCK pulses per SCEX bit (30, about 4.1 ms at 7.3 kHz)
#define SCEX_INJECTION_LOOPS 2                          // Number of SCEX injection loops (2 to cover all boards)
#define SCEX_INJECTION_ATTEMPTS 3                       // Number of SCEX injection attempts (3 to cover all boards)
#define BOARD_DETECTION_SAMPLE_PERIOD 1000              // Sample period for board detection in milliseconds (1000)
#define BOARD_DETECTION_SAMPLE_INTERVAL 1               // Sample interval for board detection in milliseconds (1)
#define BOARD_DETECTION_GATE_WFCK_LOWS_THRESHOLD 20     // Threshold for WFCK low readings (20)
#define BOARD_DETECTION_SQCK_HIGHS_THRESHOLD 100        // Threshold for SQCK high readings (100)
#define BIOS_PATCH true                                 // Enables Bios Patch task
#define BIOS_PATCH_STAGE1_DELAY 1250                    // Delay for BIOS patch stage 1 in milliseconds (1250)
#define BIOS_PATCH_STAGE1_ATTEMPTS 1                    // Number of attempts for BIOS patch stage 1 (1)
#define BIOS_PATCH_STAGE2_DELAY 17                      // Delay for BIOS patch stage 2 in microseconds (17)
#define BIOS_PATCH_STAGE3_DELAY 4                       // Delay for BIOS patch stage 3 in microseconds (4)
#define BIOS_PATCH_TIMEOUT 2000                         // Timeout for BIOS patch in milliseconds (2000)

// SCEX data
static const unsigned char SCEEData[] = {0b01011001, 0b11001001, 0b01001011, 0b01011101, 0b11101010, 0b00000010};
static const unsigned char SCEAData[] = {0b01011001, 0b11001001, 0b01001011, 0b01011101, 0b11111010, 0b00000010};
static const unsigned char SCEIData[] = {0b01011001, 0b11001001, 0b01001011, 0b01011101, 0b11011010, 0b00000010};

// Target region. Default is universal: all three regions, one after the other.
// Pick one region with a build flag:
//   -DSCEX_PAL         PAL (SCEE)
//   -DSCEX_NTSC_U      NTSC-U (SCEA)
//   -DSCEX_NTSC_J      NTSC-J (SCEI)
#if defined(SCEX_PAL)
#define SCEX_REGION 'e'
#elif defined(SCEX_NTSC_U)
#define SCEX_REGION 'a'
#elif defined(SCEX_NTSC_J)
#define SCEX_REGION 'i'
#else
#define SCEX_REGION 'u'
#endif
static const char region = SCEX_REGION;

QueueHandle_t loggerQueue;
QueueHandle_t scqkwfckDriveDataQueue;
QueueHandle_t subqDriveDataQueue;
QueueHandle_t subqRawDataQueue;
QueueHandle_t pu22modeQueue;
QueueHandle_t powerQueue;

// "Injection is currently allowed". Written only by the wobble task and read
// only by the scex task, so a plain volatile flag is enough. The wobble task
// sets it BEFORE it notifies the scex task. Starts false.
#ifdef SCEX_HIT_COUNTER
// Hit counter mode: the wobble task sets scexBusy before it notifies the scex
// task, and the scex task clears it after the pass. scexPassDone tells the
// wobble task to restart its count at the gap value.
static volatile boolean scexBusy = false;
static volatile boolean scexPassDone = false;
#else
static volatile boolean scexAllowed = false;
#endif

// Cycle counter value taken when the wobble task notifies the scex task.
// Used only to measure the wake-up latency (see ThreadInjectSCEX).
static volatile uint32_t scexNotifyCycles = 0;

// "Please detect the board type again": set when the power state changes,
// cleared by the pu22mode task just before it does the detection. A flag
// (unlike vTaskSuspend/vTaskResume) cannot be lost if the set arrives while
// the pu22mode task is busy. Starts true so the first power-on is checked.
static volatile boolean pu22modeArmed = true;

SemaphoreHandle_t powerSem;
SemaphoreHandle_t pu22modeSem;
SemaphoreHandle_t patchBiosSem;

TaskHandle_t tLoggerHandler;
TaskHandle_t tCaptureSQCKandQFCKDataHandler;
TaskHandle_t tPowerHandler;
TaskHandle_t tPu22modeHandler;
TaskHandle_t tPalBiosPatchHandler;
TaskHandle_t tCaptureSUBQPacketsHandler;
TaskHandle_t tPrintHexSUBQPacketsHandler;
TaskHandle_t tCheckSUBQWobleAreaHandler;
TaskHandle_t tInjectSCEXHandler;
TaskHandle_t tStatsHandler;
TaskHandle_t tBlinkerHandler;
TaskHandle_t tDebugHandler;

typedef struct {
    unsigned int gate_wfck_highs;
    unsigned int gate_wfck_lows;
    unsigned int sqck_highs;
    unsigned int sqck_lows;
} SCQKGateWFCKDriveDataPoint;

typedef struct {
    boolean isDataSector;
    boolean hasWobbleInCDDASpace;
    boolean option1;
    boolean option2;
    boolean garbageCollectionCheck;
    boolean isGameDisk;
    boolean checkingWobble;
} SUBQDriveDataPoint;

/**
 * Uses the ARM Cortex-M7 DWT cycle counter for precise microsecond delays.
 */
void delayMicrosecondsDWT(uint32_t us) {
    uint32_t start = ARM_DWT_CYCCNT; // Get current cycle count
    uint32_t target = (F_CPU / 1000000) * us; // Convert microseconds to cycles

    while ((ARM_DWT_CYCCNT - start) < target) {
        // Busy-wait until the required cycle count is reached
    }
}

/**
 * Enables the DWT (Data Watchpoint and Trace) cycle counter.
 * Must be called once at startup.
 */
void enableDWT() {
    ARM_DEMCR |= ARM_DEMCR_TRCENA; // Enable trace
    ARM_DWT_CTRL |= ARM_DWT_CTRL_CYCCNTENA; // Enable cycle counter
}

void sendRTOSMsg(const char* message) {
    if (DEBUG) {
        if (uxQueueSpacesAvailable(loggerQueue) > 0) {
            // The queue copies LOGGER_MSG_MAX_SIZE bytes per item, so the source
            // buffer must be exactly that size. snprintf truncates and always
            // adds the terminating NUL.
            char log[LOGGER_MSG_MAX_SIZE];
            snprintf(log, sizeof(log), "%s: %s", pcTaskGetName(NULL), message);
            // Timeout 0: never block the caller. If another task filled the last
            // slot after the check above, this message is dropped instead of
            // stalling a timing-sensitive task.
            xQueueSend(loggerQueue, log, 0);
        }
    }
}

bool readBit(int index, const unsigned char *ByteSet) {
    int byte_index = index >> 3;
    byte bits = ByteSet[byte_index];
    // same as (index - byte_index<<3) or (index%8)
    int bit_index = index & 0x7;
    byte mask = 1 << bit_index;
    return (0 != (bits & mask));
}

[[maybe_unused]] static void patchBiosTimed() {
    sendRTOSMsg("Starting PAL BIOS patch");

    digitalWriteFast(arduino::LED_BUILTIN, arduino::HIGH);
    pinMode(BIOS_A18, arduino::INPUT);
    pinMode(BIOS_D2, arduino::INPUT);

    bool pulseFound = false;

    for (int i = 0; i < BIOS_PATCH_STAGE1_ATTEMPTS; i++) {
        sendRTOSMsg("Waiting for stage 1 A18 intro pulse");

        TickType_t now = xTaskGetTickCount();

        bool timedOut = false;

        while (!digitalReadFast(BIOS_A18)) {
            if ((xTaskGetTickCount() - now) > pdMS_TO_TICKS(BIOS_PATCH_TIMEOUT)) {
                timedOut = true;
                break;
            }
        }

        if (timedOut) {
            // Do not patch blind: without the pulse the timing is unknown.
            sendRTOSMsg("Stage 1 A18 intro pulse timed out");
            pulseFound = false;
            continue;
        }

        pulseFound = true;

        sendRTOSMsg("Stage 1 A18 intro pulse found");

        vTaskDelay(pdMS_TO_TICKS(BIOS_PATCH_STAGE1_DELAY));
    }

    sendRTOSMsg("A18 intro pulse exausted all attempts");
    
    if (pulseFound) {
        // max 17us (maximize this when tuning!)
        delayMicrosecondsDWT(BIOS_PATCH_STAGE2_DELAY);
        digitalWriteFast(BIOS_A18, arduino::LOW);
        digitalWriteFast(BIOS_D2, arduino::HIGH);

        // min 2us (minimize this when tuning, after maximizing first us delay!)
        delayMicrosecondsDWT(BIOS_PATCH_STAGE3_DELAY);
        digitalWriteFast(BIOS_D2, arduino::LOW);
    } else {
        sendRTOSMsg("Failed to patch PAL BIOS");
    }

    pinMode(BIOS_A18, arduino::INPUT);
    pinMode(BIOS_D2, arduino::INPUT);
    digitalWriteFast(arduino::LED_BUILTIN, arduino::LOW);
    sendRTOSMsg("Completed PAL BIOS patch");
}

#ifdef BIOS_PATCH_AX_COUNT
// ---------------------------------------------------------------------------
// BIOS patch by AX pulse counting (method of upstream PsNee). Opt-in with
// -DBIOS_PATCH_AX_COUNT. Not verified on hardware. Models other than SCPH-102
// use upstream's numbers.
//
// AX, DX and AY are the lines named in the upstream PsNee wiring diagrams. They
// are different BIOS pins from A18 and D2 of the timed method. For the 32-pin
// BIOS V4.0 to V4.5 (SCPH-7000 to SCPH-102) the diagram shows AX on BIOS pin 5
// and DX on BIOS pin 13. Check the diagram of your BIOS chip before wiring.
//
// The patch waits for silent windows on AX, counts AX pulses, and on the last
// pulse forces DX for a very short time. Upstream's delays are cycles of a
// 16 MHz AVR; they are converted to the CPU clock here.
// ---------------------------------------------------------------------------

// Model: pick one with a build flag. Default SCPH-102 (PAL PSone).
//   -DSCPH_100  -DSCPH_102  -DSCPH_7000_7500_9000  -DSCPH_3500_5000_5500
//   -DSCPH_3000 -DSCPH_1000
#if defined(SCPH_100) || defined(SCPH_102) || defined(SCPH_7000_7500_9000) || \
    defined(SCPH_3500_5000_5500) || defined(SCPH_3000) || defined(SCPH_1000)
#else
#define SCPH_102
#endif

// Silence windows are loop counts upstream (about 3 AVR cycles per count).
// Here they are in microseconds: 1500 counts = 281 us, 32000 counts = 6000 us.
#if defined(SCPH_100) || defined(SCPH_102)
#define BIOS_SILENCE_US 281
#define BIOS_CONFIRMS 8
#define BIOS_PULSES 47
#define BIOS_OFFSET_CYCLES 47
#define BIOS_OVERRIDE_CYCLES 3
#elif defined(SCPH_7000_7500_9000)
#define BIOS_SILENCE_US 281
#define BIOS_CONFIRMS 1
#define BIOS_PULSES 15
#define BIOS_OFFSET_CYCLES 47
#define BIOS_OVERRIDE_CYCLES 3
#elif defined(SCPH_3500_5000_5500)
#define BIOS_SILENCE_US 6000
#define BIOS_CONFIRMS 1
#define BIOS_PULSES 84
#define BIOS_OFFSET_CYCLES 47
#define BIOS_OVERRIDE_CYCLES 3
#elif defined(SCPH_3000)
#define BIOS_TWO_PHASE
#define BIOS_SILENCE_US 281
#define BIOS_CONFIRMS 9
#define BIOS_PULSES 59
#define BIOS_OFFSET_CYCLES 45
#define BIOS_OVERRIDE_CYCLES 3
#define BIOS_CONFIRMS_2 206
#define BIOS_PULSES_2 42
#define BIOS_OFFSET_2_CYCLES 48
#define BIOS_OVERRIDE_2_CYCLES 3
#elif defined(SCPH_1000)
#define BIOS_TWO_PHASE
#define BIOS_SILENCE_US 281
#define BIOS_CONFIRMS 9
#define BIOS_PULSES 91
#define BIOS_OFFSET_CYCLES 45
#define BIOS_OVERRIDE_CYCLES 3
#define BIOS_CONFIRMS_2 222
#define BIOS_PULSES_2 70
#define BIOS_OFFSET_2_CYCLES 48
#define BIOS_OVERRIDE_2_CYCLES 3
#endif

// Upstream's delay starts when its interrupt routine is entered, so the real
// delay from the pulse edge is longer by the routine's entry time. This is an
// ESTIMATE in AVR cycles and may need tuning on the real console.
#ifndef BIOS_ISR_OVERHEAD_CYCLES
#define BIOS_ISR_OVERHEAD_CYCLES 20
#endif

#define BIOS_PHASE_TIMEOUT_MS 1000      // each wait for AX activity (ms)
#define BIOS_LAST_PULSE_TIMEOUT_US 5000 // last pulse, with interrupts off (us)

// The fast DX switch needs the register name of the pin, so it is built from
// BIOS_DX with the preprocessor. Change BIOS_DX at the top and this follows.
#define BIOS_CAT_(a, b, c) a##b##c
#define BIOS_CORE_PIN(pin, suffix) BIOS_CAT_(CORE_PIN, pin, suffix)
#define BIOS_DX_DDRREG BIOS_CORE_PIN(BIOS_DX, _DDRREG)
#define BIOS_DX_BITMASK BIOS_CORE_PIN(BIOS_DX, _BITMASK)

static inline uint32_t biosAvrToCpuCycles(uint32_t avrCycles) {
    return (uint32_t)(((uint64_t)avrCycles * F_CPU) / 16000000ULL);
}

static inline void biosDxOutput() { BIOS_DX_DDRREG |= BIOS_DX_BITMASK; }
static inline void biosDxInput() { BIOS_DX_DDRREG &= ~BIOS_DX_BITMASK; }

// Wait until the pin reaches the level. False if it takes longer than the timeout.
template <uint8_t PIN>
static bool biosWaitPin(bool level, uint32_t timeoutCycles) {
    uint32_t start = ARM_DWT_CYCCNT;
    while ((digitalReadFast(PIN) != 0) != level) {
        if ((ARM_DWT_CYCCNT - start) > timeoutCycles) {
            return false;
        }
    }
    return true;
}

// Wait for one pulse edge. The pin must leave the target level first, so one
// call counts one pulse.
template <uint8_t PIN>
static bool biosWaitEdge(bool rising, uint32_t timeoutCycles) {
    return biosWaitPin<PIN>(!rising, timeoutCycles) && biosWaitPin<PIN>(rising, timeoutCycles);
}

// Count silent windows on AX. A pulse restarts the current window but keeps
// the windows already counted, as upstream does.
static bool biosSilence(uint16_t confirms, uint32_t timeoutCycles) {
    const uint32_t silenceCycles = (F_CPU / 1000000UL) * BIOS_SILENCE_US;
    uint16_t seen = 0;
    uint32_t begin = ARM_DWT_CYCCNT;
    uint32_t window = begin;

    while (seen < confirms) {
        if ((ARM_DWT_CYCCNT - begin) > timeoutCycles) {
            return false;
        }
        if (digitalReadFast(BIOS_AX)) {
            if (!biosWaitPin<BIOS_AX>(false, timeoutCycles)) {
                return false;
            }
            window = ARM_DWT_CYCCNT;
        } else if ((ARM_DWT_CYCCNT - window) >= silenceCycles) {
            seen++;
            window = ARM_DWT_CYCCNT;
        }
    }
    return true;
}

// Force DX for a very short time. Call with interrupts off, right after the
// last pulse edge. delayCycles and holdCycles are CPU cycles.
static void biosOverrideDx(uint32_t delayCycles, uint32_t holdCycles, bool high) {
    uint32_t start = ARM_DWT_CYCCNT;
    while ((ARM_DWT_CYCCNT - start) < delayCycles) {
    }
    digitalWriteFast(BIOS_DX, high ? arduino::HIGH : arduino::LOW);
    biosDxOutput();
    uint32_t hold = ARM_DWT_CYCCNT;
    while ((ARM_DWT_CYCCNT - hold) < holdCycles) {
    }
    digitalWriteFast(BIOS_DX, arduino::LOW);
    biosDxInput();
}

// Count `pulses` edges on the pin, then override DX on the last one.
template <uint8_t PIN>
static bool biosCountAndOverride(uint8_t pulses, bool rising, uint32_t offsetCycles,
                                 uint32_t overrideCycles, bool high, uint32_t timeoutCycles) {
    for (uint8_t i = 1; i < pulses; i++) {
        if (!biosWaitEdge<PIN>(rising, timeoutCycles)) {
            return false;
        }
    }

    // The last pulse is timed to the cycle: no interrupt may disturb it.
    __disable_irq();
    bool got = biosWaitEdge<PIN>(rising, (F_CPU / 1000000UL) * BIOS_LAST_PULSE_TIMEOUT_US);
    if (got) {
        biosOverrideDx(biosAvrToCpuCycles(offsetCycles + BIOS_ISR_OVERHEAD_CYCLES),
                       biosAvrToCpuCycles(overrideCycles), high);
    }
    __enable_irq();
    return got;
}

static void patchBiosAxCount() {
    sendRTOSMsg("Starting BIOS patch (AX pulse counting)");

    digitalWriteFast(arduino::LED_BUILTIN, arduino::HIGH);
    pinMode(BIOS_AX, arduino::INPUT);
    pinMode(BIOS_DX, arduino::INPUT);
#ifdef BIOS_TWO_PHASE
    pinMode(BIOS_AY, arduino::INPUT);
#endif

    const uint32_t msCycles = F_CPU / 1000UL;
    const uint32_t phaseTimeout = msCycles * BIOS_PHASE_TIMEOUT_MS;
    bool patched = false;

    // Do not let other tasks interrupt the waiting.
    UBaseType_t oldPriority = uxTaskPriorityGet(NULL);
    vTaskPrioritySet(NULL, configMAX_PRIORITIES - 1);

    do {
        // Align to a pulse of AX.
        if (!biosWaitEdge<BIOS_AX>(true, msCycles * BIOS_PATCH_TIMEOUT)) {
            sendRTOSMsg("AX: no pulse, patch skipped");
            break;
        }

        if (!biosSilence(BIOS_CONFIRMS, phaseTimeout)) {
            sendRTOSMsg("AX: silent windows not found, patch skipped");
            break;
        }

#ifdef BIOS_TWO_PHASE
        // Upstream pre-sets DX high for the first override of these models.
        if (!biosCountAndOverride<BIOS_AX>(BIOS_PULSES, true, BIOS_OFFSET_CYCLES,
                                            BIOS_OVERRIDE_CYCLES, true, phaseTimeout)) {
            sendRTOSMsg("AX: pulses not counted, patch skipped");
            break;
        }

        if (!biosSilence(BIOS_CONFIRMS_2, phaseTimeout)) {
            sendRTOSMsg("AX: second silent windows not found");
            break;
        }

        if (!biosCountAndOverride<BIOS_AY>(BIOS_PULSES_2, false, BIOS_OFFSET_2_CYCLES,
                                           BIOS_OVERRIDE_2_CYCLES, false, phaseTimeout)) {
            sendRTOSMsg("AY: pulses not counted");
            break;
        }
#else
        if (!biosCountAndOverride<BIOS_AX>(BIOS_PULSES, true, BIOS_OFFSET_CYCLES,
                                            BIOS_OVERRIDE_CYCLES, false, phaseTimeout)) {
            sendRTOSMsg("AX: pulses not counted, patch skipped");
            break;
        }
#endif
        patched = true;
    } while (false);

    vTaskPrioritySet(NULL, oldPriority);

    pinMode(BIOS_AX, arduino::INPUT);
    pinMode(BIOS_DX, arduino::INPUT);
    digitalWriteFast(arduino::LED_BUILTIN, arduino::LOW);
    sendRTOSMsg(patched ? "BIOS patched" : "Failed to patch BIOS");
    sendRTOSMsg("Completed PAL BIOS patch");
}
#endif  // BIOS_PATCH_AX_COUNT

void patchBios() {
#ifdef BIOS_PATCH_AX_COUNT
    patchBiosAxCount();
#else
    patchBiosTimed();
#endif
}

void checkPower(unsigned int sqck_highs) {
    boolean power = false;

    // Attempt to peek the queue, only set power to false if the peek fails
    if (xQueuePeek(powerQueue, &power, pdMS_TO_TICKS(0)) != pdPASS) {
        sendRTOSMsg("Assuming power off");
    }

    // Evaluate the current power state
    boolean power_tmp = (sqck_highs > BOARD_DETECTION_SQCK_HIGHS_THRESHOLD);

    // Only proceed if the power state has changed
    if (power != power_tmp) {
        if (power_tmp) {
            sendRTOSMsg("Power on");
            sendRTOSMsg("Allowing path BIOS");
            if (BIOS_PATCH) {
                xSemaphoreGive(patchBiosSem);
            }
        } else {
            sendRTOSMsg("Power off");
        }

        // Update the power state and overwrite the queue
        power = power_tmp;
        xQueueOverwrite(powerQueue, &power);

        sendRTOSMsg("Re-arming pu22mode detection");
        pu22modeArmed = true;
    }
}

void checkPu22mode(unsigned int gate_wfck_lows) {

    // Board detection
    //
    // GATE: __-----------------------  // this is a PU-7 .. PU-20 board!
    //
    // WFCK: __-_-_-_-_-_-_-_-_-_-_-_-  // this is a PU-22 or newer board!
  
    boolean pu22mode = false;

    // Attempt to peek the queue, only set pu22mode to false if the peek fails
    if (xQueuePeek(pu22modeQueue, &pu22mode, pdMS_TO_TICKS(0)) != pdPASS) {
        sendRTOSMsg("Assuming Oldcrow mode");
    }

    // Evaluate the current pu22mode state
    boolean pu22mode_tmp = (gate_wfck_lows > BOARD_DETECTION_GATE_WFCK_LOWS_THRESHOLD);

    // Only proceed if the pu22mode state has changed
    if (pu22mode != pu22mode_tmp) {
        if (pu22mode_tmp) {
            sendRTOSMsg("Pu22 mode");
        } else {
            sendRTOSMsg("Oldcrow mode");
        }

        // Update the pu22mode state and overwrite the queue
        pu22mode = pu22mode_tmp;
        xQueueOverwrite(pu22modeQueue, &pu22mode);
    }
}

SCQKGateWFCKDriveDataPoint captureSQCKandGateWFCK() {
    unsigned int gate_wfck_highs = 0;
    unsigned int gate_wfck_lows = 0;
    unsigned int sqck_highs = 0;
    unsigned int sqck_lows = 0;

    TickType_t now = xTaskGetTickCount();

    while ((xTaskGetTickCount() - now) < pdMS_TO_TICKS(BOARD_DETECTION_SAMPLE_PERIOD)) {
        if (digitalReadFast(SQCK) == 1) sqck_highs++;
        if (digitalReadFast(SQCK) == 0) sqck_lows++;
        if (digitalReadFast(GATE_WFCK) == 1) gate_wfck_highs++;
        if (digitalReadFast(GATE_WFCK) == 0) gate_wfck_lows++;

        // 1ms interval -> 1000 reads
        vTaskDelay(pdMS_TO_TICKS(BOARD_DETECTION_SAMPLE_INTERVAL));
    }

    SCQKGateWFCKDriveDataPoint p = {
        gate_wfck_highs,
        gate_wfck_lows,
        sqck_highs,
        sqck_lows
    };

    return p;
}

void captureSUBQPackets(byte *scbuf_ptr) {
    TickType_t now = xTaskGetTickCount();
    byte bitbuf = 0;
    bool sample = 0;

    for (byte scpos = 0; scpos < SUBQ_PACKET_LENGTH; scpos++) {
        for (byte bitpos = 0; bitpos < 8; bitpos++) {
            while (digitalReadFast(SQCK) == 1) {
                // Convert timeout from microseconds to ticks
                TickType_t timeoutTicks = SUBQ_CAPTURE_TIMEOUT / (1000000 / configTICK_RATE_HZ);
                
                if ((xTaskGetTickCount() - now) > timeoutTicks) {
                    // Idle gap: the next clock edge starts a new packet. Restart at
                    // byte 0, bit 0. Keeping the old bit position would shift every
                    // byte of the packet by that many bits.
                    scpos = 0;
                    bitpos = 0;
                    bitbuf = 0;
                    now = xTaskGetTickCount();
                    continue;
                }
            }

            // Wait for clock to go low
            while (digitalReadFast(SQCK) == 0);

            sample = digitalReadFast(SUBQ);
            bitbuf |= sample << bitpos;

            // Update now to the latest tick count
            now = xTaskGetTickCount();
        }

        scbuf_ptr[scpos] = bitbuf;
        bitbuf = 0;
    }
}

void printHexSUBQPackets(byte *scbuf_ptr) {
    size_t lenght = SUBQ_PACKET_LENGTH * 3 + 1;
    size_t remaining = lenght;
    char buffer[lenght] = {0};
    char *ptr = buffer;

    for (size_t i = 0; i < SUBQ_PACKET_LENGTH; i++) {
        int written = snprintf(ptr, remaining, "%02X ", scbuf_ptr[i]);
        if (written < 0 || (size_t)written >= remaining) {
            break;
        }
        ptr += written;
        remaining -= written;
    }
    sendRTOSMsg(buffer);
}

SUBQDriveDataPoint parseSUBQPacket(byte *scbuf_ptr) {
    // we only want to unlock game discs (0x41) and only if the read head is in the outer TOC area
    // we want to see a TOC sector repeatedly before injecting (helps with timing and marginal lasers)
    // all this logic is because we don't know if the HC-05 is actually processing a getSCEX() command
    // while the laser lens moves to correct for the error, they can pick up a few TOC sectors
  
    boolean isDataSector = (((scbuf_ptr[0] & 0x40) == 0x40) && (((scbuf_ptr[0] & 0x10) == 0) && ((scbuf_ptr[0] & 0x80) == 0)));
    boolean hasWobbleInCDDASpace = (isDataSector || scbuf_ptr[0] == 0x01);				        // [0] = 0x41 (psx game disk) then goto 0x01
    boolean option1 = scbuf_ptr[2] == 0xA0 || scbuf_ptr[2] == 0xA1 || scbuf_ptr[2] == 0xA2;		// if [2] = A0, A1, A2 ..
    boolean option2 = scbuf_ptr[2] == 0x01 && (scbuf_ptr[3] >= 0x98 || scbuf_ptr[3] <= 0x02);	// .. or = 01 but then [3] is either > 98 or < 02
    boolean garbageCollectionCheck = scbuf_ptr[1] == 0x00 && scbuf_ptr[6] == 0x00;
    boolean isGameDisk = isDataSector && (option1 || option2) && garbageCollectionCheck;
    boolean checkingWobble = hasWobbleInCDDASpace && garbageCollectionCheck;

    SUBQDriveDataPoint p = {
        isDataSector,
        hasWobbleInCDDASpace,
        option1,
        option2,
        garbageCollectionCheck,
        isGameDisk,
        checkingWobble,
    };

    return p;
}

// Wait until GATE_WFCK is at the given level. Returns false if it does not get
// there within about 1 ms (the WFCK period is about 140 us), so a lost clock
// cannot hang the task.
static bool waitGateWfck(bool level) {
    const uint32_t timeoutCycles = F_CPU / 1000;
    uint32_t start = ARM_DWT_CYCCNT;

    while ((digitalReadFast(GATE_WFCK) != 0) != level) {
        if ((ARM_DWT_CYCCNT - start) > timeoutCycles) {
            return false;
        }
    }
    return true;
}

// PU-22 and later: one SCEX bit lasts a fixed number of WFCK pulses, so the bit
// edges follow the console clock. DATA goes low on each falling edge. On the
// rising edge it goes high again, but only for a 1 bit.
static bool injectBitPu22(bool bit) {
    pinMode(DATA, arduino::OUTPUT);

    for (uint8_t count = 0; count < SCEX_INJECTION_WFCK_PULSES; count++) {
        if (!waitGateWfck(false)) {
            return false;
        }
        digitalWriteFast(DATA, arduino::LOW);

        if (!waitGateWfck(true)) {
            return false;
        }
        if (bit) {
            digitalWriteFast(DATA, arduino::HIGH);
        }
    }
    return true;
}

void injectSCEXLoop() {
    boolean pu22mode = false;

    if (xQueuePeek(pu22modeQueue, &pu22mode, pdMS_TO_TICKS(0)) != pdPASS) {
        sendRTOSMsg("Assuming Oldcrow");
    }

    // Universal mode injects every region in turn, with the same silence
    // between them. A single region keeps the original timing exactly.
    const unsigned char *targets[3] = {SCEEData, SCEAData, SCEIData};
    size_t targetCount = 3;
    if (region == 'e') {
        targets[0] = SCEEData;
        targetCount = 1;
    } else if (region == 'a') {
        targets[0] = SCEAData;
        targetCount = 1;
    } else if (region == 'i') {
        targets[0] = SCEIData;
        targetCount = 1;
    }

    sendRTOSMsg("SCEX inj begin");
    digitalWriteFast(arduino::LED_BUILTIN, arduino::HIGH);

    bool wfckLost = false;

    for (size_t loop_counter = 0; loop_counter < SCEX_INJECTION_LOOPS && !wfckLost; loop_counter++) {
      for (size_t target_counter = 0; target_counter < targetCount && !wfckLost; target_counter++) {
        const unsigned char *scexData = targets[target_counter];

        for (size_t attempts_counter = 0; attempts_counter < SCEX_INJECTION_ATTEMPTS && !wfckLost; attempts_counter++) {
            for (byte bit_counter = 0; bit_counter < 44; bit_counter++) {
                bool bit = readBit(bit_counter, scexData);

                if (pu22mode) {
                    if (!injectBitPu22(bit)) {
                        wfckLost = true;
                        break;
                    }
                } else if (!bit) {
                    pinMode(DATA, arduino::OUTPUT);
                    digitalWriteFast(DATA, arduino::LOW);
                    delayMicrosecondsDWT(SCEX_INJECTION_BITS_DELAY);
                } else {
                    pinMode(DATA, arduino::INPUT);
                    delayMicrosecondsDWT(SCEX_INJECTION_BITS_DELAY);
                }
            }

            pinMode(DATA, arduino::OUTPUT);
            digitalWriteFast(DATA, arduino::LOW);
        }

        if (wfckLost) {
            break;
        }

        // HC-05 waits for a bit of silence (pin low) before it begins decoding
        vTaskDelay(pdMS_TO_TICKS(pu22mode ? SCEX_INJECTION_LOOP_DELAY_PU22 : SCEX_INJECTION_LOOP_DELAY_OLDCROW));
      }
    }

    if (wfckLost) {
        sendRTOSMsg("WFCK lost, injection aborted");
    }

    if (!pu22mode) {
        pinMode(GATE_WFCK, arduino::INPUT);
    }

    pinMode(DATA, arduino::INPUT);
    digitalWriteFast(arduino::LED_BUILTIN, arduino::LOW);
    sendRTOSMsg("SCEX inj end");
}

void printStats() {
    TaskStatus_t taskStatusArray[MAX_TASK_NUM];
    UBaseType_t taskCount;
    uint32_t totalRunTime;

    taskCount = uxTaskGetSystemState(taskStatusArray, MAX_TASK_NUM, &totalRunTime);

    for (UBaseType_t i = 0; i < taskCount; i++) {
        char log[LOGGER_MSG_MAX_SIZE];

        sniprintf(log, LOGGER_MSG_MAX_SIZE, "Task: %s\t State: %d\t Priority: %lu\t Stack: %lu\t  Runtime: %lu",
            taskStatusArray[i].pcTaskName,
            taskStatusArray[i].eCurrentState,
            (unsigned long)taskStatusArray[i].uxCurrentPriority,
            (unsigned long)taskStatusArray[i].usStackHighWaterMark,
            (unsigned long)taskStatusArray[i].ulRunTimeCounter
        );
        sendRTOSMsg(log);
    }
}

void checkTaskCreation(BaseType_t result) {
    if (result != pdPASS){
        Serial.print("Task creation failed!\n");
        for (;;);
    }
}

static void ThreadLogger(void*) {
    char receivedMessage[LOGGER_MSG_MAX_SIZE];

   for (;;) {
        if (xQueueReceive(loggerQueue, &receivedMessage, portMAX_DELAY)) {
            Serial.println(receivedMessage);
        }
    }
}

static void ThreadCaptureSQCKandQFCKData(void*) {
    SCQKGateWFCKDriveDataPoint p;
   for (;;) {
        p = captureSQCKandGateWFCK();
        xQueueOverwrite(scqkwfckDriveDataQueue, &p);
        xSemaphoreGive(powerSem);
        xSemaphoreGive(pu22modeSem);
        vTaskDelay(pdMS_TO_TICKS(250));
    }
}

static void ThreadPower(void*) {
    SCQKGateWFCKDriveDataPoint p;
    for (;;) {
        xSemaphoreTake(powerSem, portMAX_DELAY);
        if (xQueuePeek(scqkwfckDriveDataQueue, &p, pdMS_TO_TICKS(0)) == pdPASS) {
            checkPower(p.sqck_highs);
        }
    }
}

static void ThreadPu22mode(void*) {
    boolean power;
    SCQKGateWFCKDriveDataPoint p;

    for (;;) {
        xSemaphoreTake(pu22modeSem, portMAX_DELAY);
        if (!pu22modeArmed) {
            continue;  // already detected for this power-on; wait for the next power change
        }
        if (xQueuePeek(powerQueue, &power, pdMS_TO_TICKS(0)) == pdPASS) {
            if (power) {
                // Clear BEFORE detecting: if the power state changes again while
                // we are busy, the flag is set again and nothing is lost.
                pu22modeArmed = false;
                if (xQueuePeek(scqkwfckDriveDataQueue, &p, pdMS_TO_TICKS(0)) == pdPASS) {
                    checkPu22mode(p.gate_wfck_lows);
                }
            }
        }
    }
}

#ifdef BIOS_PATCH_TRACE
// ---------------------------------------------------------------------------
// BIOS patch trace (-DBIOS_PATCH_TRACE). Read only: it never drives any pin.
// From the start of the scheduler it records every edge of AX (BIOS_AX) for
// BIOS_TRACE_MS, then prints a summary: the lengths of the quiet gaps (to set
// the silence windows) and the bursts of pulses (to check the pulse counts).
// While it records, it runs above the other tasks, so the disc may not boot.
// ---------------------------------------------------------------------------
#ifndef BIOS_TRACE_MS
#define BIOS_TRACE_MS 2500
#endif
#define BIOS_TRACE_MAX_EDGES 4096
#define BIOS_TRACE_BURST_GAP_US 200  // a gap this long starts a new burst
#define BIOS_TRACE_MAX_BURSTS 50

static_assert((uint64_t)(F_CPU / 1000UL) * BIOS_TRACE_MS < 0x80000000ULL, "BIOS_TRACE_MS is too long");

// Bit 31 is the level after the edge; the other bits are CPU cycles since the start.
static uint32_t biosTraceEdges[BIOS_TRACE_MAX_EDGES];

static void ThreadBiosTrace(void*) {
    pinMode(BIOS_AX, arduino::INPUT);

    const uint32_t cyclesPerUs = F_CPU / 1000000UL;
    const uint32_t windowCycles = (F_CPU / 1000UL) * BIOS_TRACE_MS;
    uint32_t count = 0;
    uint32_t overflow = 0;
    bool last = digitalReadFast(BIOS_AX) != 0;
    const bool initial = last;
    const uint32_t start = ARM_DWT_CYCCNT;

    for (;;) {
        uint32_t elapsed = ARM_DWT_CYCCNT - start;
        if (elapsed >= windowCycles) {
            break;
        }
        bool now = digitalReadFast(BIOS_AX) != 0;
        if (now != last) {
            if (count < BIOS_TRACE_MAX_EDGES) {
                biosTraceEdges[count++] = elapsed | (now ? 0x80000000UL : 0);
            } else {
                overflow++;
            }
            last = now;
        }
    }

    char msg[LOGGER_MSG_MAX_SIZE];
    uint32_t printed = 0;
    auto say = [&]() {
        sendRTOSMsg(msg);
        if (++printed % 16 == 0) {
            vTaskDelay(pdMS_TO_TICKS(20));  // let the logger drain its queue
        }
    };

    snprintf(msg, sizeof(msg), "AX trace: %u ms, %lu edges, %lu lost, start level %d",
             (unsigned)BIOS_TRACE_MS, (unsigned long)count, (unsigned long)overflow, initial ? 1 : 0);
    say();

    // Quiet gaps: time from a falling edge to the next rising edge.
    static const uint32_t binUs[] = {5, 20, 100, 281, 515, 1000, 5000};
    uint32_t bins[8] = {0};
    for (uint32_t i = 0; i + 1 < count; i++) {
        bool level = (biosTraceEdges[i] & 0x80000000UL) != 0;
        bool nextLevel = (biosTraceEdges[i + 1] & 0x80000000UL) != 0;
        if (!level && nextLevel) {
            uint32_t us = ((biosTraceEdges[i + 1] & 0x7FFFFFFFUL) - (biosTraceEdges[i] & 0x7FFFFFFFUL)) / cyclesPerUs;
            uint32_t b = 0;
            while (b < 7 && us >= binUs[b]) {
                b++;
            }
            bins[b]++;
        }
    }
    snprintf(msg, sizeof(msg), "low gaps us: <5:%lu <20:%lu <100:%lu <281:%lu <515:%lu",
             (unsigned long)bins[0], (unsigned long)bins[1], (unsigned long)bins[2],
             (unsigned long)bins[3], (unsigned long)bins[4]);
    say();
    snprintf(msg, sizeof(msg), "low gaps us: <1000:%lu <5000:%lu >=5000:%lu",
             (unsigned long)bins[5], (unsigned long)bins[6], (unsigned long)bins[7]);
    say();

    // Bursts of pulses, separated by gaps of at least BIOS_TRACE_BURST_GAP_US.
    uint32_t burst = 0;
    uint32_t i = 0;
    uint32_t prevEnd = 0;
    while (i < count && burst < BIOS_TRACE_MAX_BURSTS) {
        uint32_t first = i;
        uint32_t rises = 0;
        uint32_t lastEdge = biosTraceEdges[i] & 0x7FFFFFFFUL;
        while (i < count) {
            uint32_t t = biosTraceEdges[i] & 0x7FFFFFFFUL;
            if (i > first && (t - lastEdge) / cyclesPerUs >= BIOS_TRACE_BURST_GAP_US) {
                break;
            }
            if (biosTraceEdges[i] & 0x80000000UL) {
                rises++;
            }
            lastEdge = t;
            i++;
        }
        uint32_t begin = biosTraceEdges[first] & 0x7FFFFFFFUL;
        snprintf(msg, sizeof(msg), "burst %lu: t=%lu.%03lu ms rises=%lu dur=%lu us gap=%lu us",
                 (unsigned long)burst,
                 (unsigned long)(begin / cyclesPerUs / 1000), (unsigned long)((begin / cyclesPerUs) % 1000),
                 (unsigned long)rises, (unsigned long)((lastEdge - begin) / cyclesPerUs),
                 (unsigned long)((begin - prevEnd) / cyclesPerUs));
        say();
        prevEnd = lastEdge;
        burst++;
    }
    if (i < count) {
        sendRTOSMsg("AX trace: more bursts not shown");
    }
    sendRTOSMsg("AX trace done");

    vTaskDelete(NULL);
}
#endif  // BIOS_PATCH_TRACE

static void ThreadPalBiosPatch(void*) {
   for (;;) {
        xSemaphoreTake(patchBiosSem, portMAX_DELAY);
        patchBios();
    }
}

static void ThreadCaptureSUBQPackets(void*) {
    byte scbuf[SUBQ_PACKET_LENGTH] = { 0 };
    byte *scbuf_ptr = scbuf;

   for (;;) {
        captureSUBQPackets(scbuf_ptr);
        xQueueSend(subqRawDataQueue, scbuf, portMAX_DELAY);
    }
}

[[maybe_unused]] static void ThreadPrintHexSUBQPackets(void*) {
    byte scbuf[SUBQ_PACKET_LENGTH] = { 0 };
    byte *scbuf_ptr = scbuf;

   for (;;) {
        if (xQueuePeek(subqRawDataQueue, &scbuf, pdMS_TO_TICKS(0)) == pdPASS) {
            printHexSUBQPackets(scbuf_ptr);
        }
    }
}

static void ThreadCheckSUBQWobleArea(void*) {
    byte scbuf[SUBQ_PACKET_LENGTH] = { 0 };
    byte *scbuf_ptr = scbuf;
    SUBQDriveDataPoint p;
#ifdef SCEX_HIT_COUNTER
    uint8_t hits = 0;
#else
    boolean scexAllow = false;
    TickType_t lastAllowTime = 0;
#endif

    for (;;) {
        xQueueReceive(subqRawDataQueue, &scbuf, portMAX_DELAY);
#ifndef SCEX_HIT_COUNTER
        boolean wasAllowed = scexAllow;
#endif
        p = parseSUBQPacket(scbuf_ptr);

#ifdef SCEX_HIT_COUNTER
        if (scexPassDone) {
            scexPassDone = false;
            hits = SCEX_HIT_TRIGGER - SCEX_HIT_GAP;
        }

        // While a pass runs, packets are not counted (upstream cannot read them
        // either while it injects).
        if (!scexBusy) {
            // The first hit needs the TOC or track 01 pattern. Later hits only
            // need a valid sector, as long as the count is above 0.
            boolean hit = p.isGameDisk || (hits > 0 && p.checkingWobble);
            if (hit) {
                if (hits < 255) {
                    hits++;
                }
            } else if (hits > 0) {
                hits--;
            }

            if (hits >= SCEX_HIT_TRIGGER) {
                scexBusy = true;
                sendRTOSMsg("SCEX inj trigger");
                scexNotifyCycles = ARM_DWT_CYCCNT;
                xTaskNotifyGive(tInjectSCEXHandler);
            }
        }

        xQueueOverwrite(subqDriveDataQueue, &p);
#else

        if (p.isGameDisk || p.checkingWobble) {
            scexAllow = true;
            lastAllowTime = xTaskGetTickCount();  // Reset timeout timer
            sendRTOSMsg("SCEX inj allow");
        } else if (scexAllow && (xTaskGetTickCount() - lastAllowTime) > pdMS_TO_TICKS(SCEX_INJECTION_TIMEOUT)) {
            scexAllow = false;
            sendRTOSMsg("SCEX inj timeout");
        }

        scexAllowed = scexAllow;
        xQueueOverwrite(subqDriveDataQueue, &p);

        // Wake the scex task only when injection becomes allowed. The scex task
        // has a higher priority, so it preempts this task right away.
        if (scexAllow && !wasAllowed) {
            scexNotifyCycles = ARM_DWT_CYCCNT;
            xTaskNotifyGive(tInjectSCEXHandler);
        }
#endif
    }
}

#ifdef SCEX_HIT_COUNTER
// One injection pass for each trigger of the wobble task.
static void ThreadInjectSCEX(void*) {
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        uint32_t wakeCycles = ARM_DWT_CYCCNT - scexNotifyCycles;

        injectSCEXLoop();

        // Logged after the pass so it cannot delay the injection itself.
        char msg[40];
        snprintf(msg, sizeof(msg), "wake latency: %lu cycles", (unsigned long)wakeCycles);
        sendRTOSMsg(msg);

        scexPassDone = true;
        scexBusy = false;
    }
}
#else
static void ThreadInjectSCEX(void*) {
    uint32_t wakeCycles = 0;
    boolean haveLatency = false;

    for (;;) {
        if (scexAllowed) {
            injectSCEXLoop();

            // Logged after the loop so it cannot delay the injection itself.
            if (haveLatency) {
                char msg[40];
                snprintf(msg, sizeof(msg), "wake latency: %lu cycles", (unsigned long)wakeCycles);
                sendRTOSMsg(msg);
                haveLatency = false;
            }
        } else {
            // Nothing to do. Notifications that arrived while we were injecting
            // are stale: discard them, or the sleep below would return at once
            // and report a wrong wake latency.
            ulTaskNotifyTake(pdTRUE, 0);
            // The wobble task sets the flag BEFORE it notifies. If it was set
            // again after the check above, run again; if not, any later
            // notification is new and wakes the sleep below.
            if (scexAllowed) {
                continue;
            }
            // Sleep until the wobble task notifies us.
            ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
            wakeCycles = ARM_DWT_CYCCNT - scexNotifyCycles;
            haveLatency = true;
        }
    }
}
#endif  // SCEX_HIT_COUNTER

[[maybe_unused]] static void ThreadStats(void*) {
   for (;;) {
        printStats();
        vTaskDelay(pdMS_TO_TICKS(10000));
    }
}

[[maybe_unused]] static void ThreadDebug(void*) {
    boolean pu22mode = false;
    boolean power = false;
    SUBQDriveDataPoint p1;

    for (;;) {
        if (xQueuePeek(powerQueue, &power, pdMS_TO_TICKS(0)) == pdPASS) {
            size_t powerStrLength = 10;
            char powerStr[powerStrLength];
            snprintf(powerStr, powerStrLength, "power: %d", power);
            sendRTOSMsg(powerStr);
        }
        
        if (xQueuePeek(pu22modeQueue, &pu22mode, pdMS_TO_TICKS(0)) == pdPASS) {
            size_t pu22modeStrLength = 14;
            char pu22modeStr[pu22modeStrLength];
            snprintf(pu22modeStr, pu22modeStrLength, "pu22mode: %d", pu22mode);
            sendRTOSMsg(pu22modeStr);
        }

        if (xQueuePeek(subqDriveDataQueue, &p1, pdMS_TO_TICKS(0)) == pdPASS) {
            size_t subqDriveDataStrLenght = 20;
            char subqDriveDataStr[subqDriveDataStrLenght];
            snprintf(subqDriveDataStr, subqDriveDataStrLenght, "game: %d wobble: %d", p1.isGameDisk, p1.checkingWobble);
            sendRTOSMsg(subqDriveDataStr);
        }

        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

[[maybe_unused]] static void ThreadBlinker(void*) {
    for (;;) {    
        vTaskDelay(pdMS_TO_TICKS(1000));
        digitalWriteFast(arduino::LED_BUILTIN, arduino::HIGH);
        vTaskDelay(pdMS_TO_TICKS(1000));
        digitalWriteFast(arduino::LED_BUILTIN, arduino::LOW);
    }
}

FLASHMEM __attribute__((noinline)) void setup() {
    pinMode(SQCK, arduino::INPUT);
    pinMode(SUBQ, arduino::INPUT);
    pinMode(DATA, arduino::INPUT);
    pinMode(GATE_WFCK, arduino::INPUT);
    pinMode(arduino::LED_BUILTIN, arduino::OUTPUT);

    enableDWT();

    if (DEBUG) {
        Serial.begin(115200);
        Serial.println(PSTR("Booting FreeRTOS kernel " tskKERNEL_VERSION_NUMBER ""));
        Serial.println(PSTR("Built by gcc " __VERSION__ " (newlib " _NEWLIB_VERSION ") on " __DATE__ ""));
        // All task delays are converted with pdMS_TO_TICKS, so they follow the
        // tick rate; printing it makes the tick length visible at boot.
        Serial.print("RTOS tick rate: ");
        Serial.print((unsigned long)configTICK_RATE_HZ);
        Serial.println(" Hz");
        if (CrashReport) {
            Serial.print(CrashReport);
            Serial.println();
            Serial.flush();
        }
    }

    loggerQueue = xQueueCreate(LOGGER_BUFFER_SIZE, LOGGER_MSG_MAX_SIZE);
    scqkwfckDriveDataQueue = xQueueCreate(1, sizeof(SCQKGateWFCKDriveDataPoint));
    subqDriveDataQueue = xQueueCreate(1, sizeof(SUBQDriveDataPoint));
    subqRawDataQueue = xQueueCreate(SUBQ_QUEUE_SIZE, sizeof(byte) * SUBQ_PACKET_LENGTH);
    pu22modeQueue = xQueueCreate(1, sizeof(boolean));
    powerQueue = xQueueCreate(1, sizeof(boolean));
    powerSem = xSemaphoreCreateBinary();
    pu22modeSem = xSemaphoreCreateBinary();
    patchBiosSem = xSemaphoreCreateBinary();

    checkTaskCreation(xTaskCreate(ThreadCaptureSQCKandQFCKData, "sqckqfck", 256, NULL, 1, &tCaptureSQCKandQFCKDataHandler));
    checkTaskCreation(xTaskCreate(ThreadPower, "power", 256, NULL, 1, &tPowerHandler));
    checkTaskCreation(xTaskCreate(ThreadPu22mode, "pu22mode", 256, NULL, 1, &tPu22modeHandler));
    checkTaskCreation(xTaskCreate(ThreadCaptureSUBQPackets, "subq", 256, NULL, 1, &tCaptureSUBQPacketsHandler));
    checkTaskCreation(xTaskCreate(ThreadCheckSUBQWobleArea, "wobble", 256, NULL, 1, &tCheckSUBQWobleAreaHandler));
    checkTaskCreation(xTaskCreate(ThreadInjectSCEX, "scex", 256, NULL, 2, &tInjectSCEXHandler));

    if (BIOS_PATCH) {
        checkTaskCreation(xTaskCreate(ThreadPalBiosPatch, "bios", 256, NULL, 1, &tPalBiosPatchHandler));
    }

    if (DEBUG) {
        checkTaskCreation(xTaskCreate(ThreadLogger, "logger", 512, NULL, 1, &tLoggerHandler));
#ifdef BIOS_PATCH_TRACE
        checkTaskCreation(xTaskCreate(ThreadBiosTrace, "trace", 768, NULL, configMAX_PRIORITIES - 1, NULL));
#endif
        // Optional debug tasks, enabled with build flags (see platformio.ini).
#ifdef DEBUG_HEX_SUBQ
        checkTaskCreation(xTaskCreate(ThreadPrintHexSUBQPackets, "hex", 256, NULL, 1, &tPrintHexSUBQPacketsHandler));
#endif
#ifdef DEBUG_STATS
        checkTaskCreation(xTaskCreate(ThreadStats, "stats", 512, NULL, 1, &tStatsHandler));
#endif
#ifdef DEBUG_STATE
        checkTaskCreation(xTaskCreate(ThreadDebug, "debug", 256, NULL, 1, &tDebugHandler));
#endif
#ifdef DEBUG_BLINK
        checkTaskCreation(xTaskCreate(ThreadBlinker, "blinker", 128, NULL, 1, &tBlinkerHandler));
#endif

        Serial.println("Starting RTOS scheduler");
        Serial.flush();
    }

    vTaskStartScheduler();
}

int main() {
    setup();

    return 1;
}
