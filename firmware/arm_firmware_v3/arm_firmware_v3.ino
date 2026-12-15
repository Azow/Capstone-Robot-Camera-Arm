// Arm firmware for the BigTreeTech Octopus with the STM32F446ZE: protocol v3.
//
// Protocol v3 (docs/source_of_truth_plan.md, Phase 4): this sketch holds NO motor config. The
// driver table (which joint is on which slot, driver type, current, microsteps, invert_dir)
// comes from arm_config's arm.yaml: arm_bridge sends it with DRIVER/COMMIT when it connects,
// then LIMITS. Until a table is committed every driver stays disabled and motion and bring-up
// commands answer NOT_CONFIGURED. Pin maps, sense resistors and timing stay here.
// (The protocol v2 sketch, ../arm_firmware with the table compiled in, was removed 2026-12-11.)
//
// Takes protocol lines over USB serial, queues timed move segments, and steps every joint
// from a 50 kHz timer interrupt. Design decisions and the serial protocol (section 4):
// docs/control_system_decisions.md. How to build and flash: ../README.md.
//
// build_opt.h, next to this file, tells the compiler the board has a 12 MHz crystal.
//
// Sections, in order:
//   1. Settings        joints, the runtime driver table, driver limits
//   2. Pin map         Octopus F446 pins
//   3. Types           motion queue, protocol
//   4. Hardware        safe startup, STEP/DIR pins, TMC driver setup, clock
//   5. Motion          segment queue and the Bresenham step generator (interrupt side)
//   6. Protocol        serial commands (incl. DRIVER/COMMIT), checks, replies, events,
//                      watchdog
//   7. Bring-up        HELP, INFO, DRIVERS, ENDSTOPS, SPIN (for testing by hand), and in the
//                      bench build, STALLSEEK (focus stall test)
//   8. setup / loop
//
// The other end of the protocol is src/arm_bridge (protocol.py), and the Python fake board
// (fake_board.py) implements the same rules: keep all three in step.

#include <Arduino.h>
#include <SPI.h>
#include <SoftwareSerial.h>
#include <TMCStepper.h>  // Library Manager: TMCStepper by teemuatlut, 0.7.3
#include <ctype.h>
#include <errno.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// Catch the Arduino IDE settings that would build fine but not work on the board.
#if !defined(STM32F446xx)
#error "Wrong board: Tools > Board > STM32 MCU based boards > Generic STM32F4 series, Board part number > Generic F446ZETx"
#endif
#if !defined(USBD_USE_CDC)
#error "USB serial is off: Tools > USB support > CDC (generic 'Serial' supersede U(S)ART)"
#endif
// The HAL computes every clock frequency (millis, delays, baud rates) from HSE_VALUE.
#if !defined(HSE_VALUE) || HSE_VALUE != 12000000U
#error "HSE_VALUE is not 12 MHz: build_opt.h must be in the sketch folder"
#endif

// =============================================================================================
// 1. Settings
// =============================================================================================
// Decisions D-10, D-12, D-16, D-35. The motors, currents and microsteps are in
// src/arm_config/config/arm.yaml, not here.

const char* const kFirmwareVersion = "0.11";  // 0.11: second cooling fan (J51 = FAN1) on too

// Which firmware this is:
//   1 = bench build: everything below plus the bench test commands (STALLSEEK, the focus stall
//       test used by arm_bench's motor_test window). They can drive a motor into a hard stop,
//       so they are left out of the run build.
//   0 = run build: what the arm runs paths with.
// INFO prints build=bench or build=run. Everything else is the same in both.
#define BENCH_TESTS 1

// Protocol order. FOCUS is the lens's focus ring (D-35): the PC turns camera-to-subject
// distance into a ring angle and sends it in steps like any other joint.
enum Joint : uint8_t { THETA, Z, R, YAW, PITCH, FOCUS, kJointCount };

enum class DriverType : uint8_t { TMC5160, TMC2209 };

const size_t kMaxDrivers = 8;     // one per slot
const size_t kDriverNameSize = 8;  // 7 characters and the terminator

// One row of the driver table, as DRIVER sends it.
struct DriverConfig {
  char name[kDriverNameSize];
  Joint joint;
  uint8_t slot;  // index into kSlotPins (Driver n)
  DriverType type;
  bool invert_dir;
  uint16_t run_current_ma;  // RMS
  uint16_t microsteps;
};

const char* const kJointNames[kJointCount] = {"THETA", "Z", "R", "YAW", "PITCH", "FOCUS"};

// The driver table, from arm_config's arm.yaml via DRIVER/COMMIT (section 6). Empty until the
// first COMMIT, then fixed until reset: the pins and driver objects are set up once.
//   - A joint's endstop is the STOP_n matching its FIRST driver's slot (jointEndstop()), so Z1
//     is listed before Z2.
//   - FOCUS and PITCH have no optical switch: they home by stall (D-36), so their slots
//     (Driver1, Driver2) keep the DIAG jumper and their STOP_n reads the TMC2209's stall
//     output (the backstop). Moving either to another slot in arm.yaml also means moving that
//     jumper on the board. Remove the DIAG jumper on every other slot.
//   - THETA and YAW home to optical gates (D-40) wired to their first slot's DIAG connector
//     (THETA DIAG7, YAW DIAG3): with the jumper fitted the driver's DIAG output would fight
//     the gate.
//   - Drivers on one joint always get the same steps and must have the same current and
//     microsteps (D-12). Every motor is 1.8 deg; hold current is half the run current
//     (TMCStepper's default hold multiplier).
DriverConfig driverTable[kMaxDrivers];
size_t driverCount = 0;          // 0 until committed
bool driversConfigured = false;  // a table has been committed

// Highest run current COMMIT accepts, mA RMS: TMCStepper's full scale with the sense resistors
// below, 325 mV / (Rsense + 0.02) / sqrt(2). arm_config checks the same numbers.
const uint16_t kMaxCurrent5160 = 2400;
const uint16_t kMaxCurrent2209 = 1750;
const uint16_t kMinCurrent = 50;

// Sense resistors set the current scale. VERIFY against the driver boards: if the value here
// is higher than the real resistor, the motors get MORE current than requested.
const float kRSense5160 = 0.075f;  // BTT TMC5160T Pro (BTT wiki; used by the driver test sketch)
const float kRSense2209 = 0.110f;  // BTT TMC2209

const uint32_t kTmc2209Baud = 19200;  // software UART; the TMC2209 detects the baud rate

// =============================================================================================
// 2. Pin map
// =============================================================================================
// The Octopus V1.0/V1.1 and Octopus Pro V1.0/V1.0.1 pins (Klipper's
// generic-bigtreetech-octopus-v1.1.cfg), checked against the team's driver test sketch that
// ran on this board.
//
// Do not copy pins from the Octopus Pro v1.1 (H723) config: some differ. Driver3's enable
// pin is PA0 here; on the Pro v1.1 it is PA2, which here is the HE0 heater output.

struct DriverSlotPins {
  uint32_t step;
  uint32_t dir;
  uint32_t enable;   // active low
  uint32_t cs_uart;  // SPI chip select (TMC5160) or single-wire UART (TMC2209)
};

// Indexed by the slot number printed on the board (Driver0 .. Driver7).
const DriverSlotPins kSlotPins[8] = {
    {PF13, PF12, PF14, PC4},  // Driver0
    {PG0, PG1, PF15, PD11},   // Driver1
    {PF11, PG3, PG5, PC6},    // Driver2
    {PG4, PC1, PA0, PC7},     // Driver3
    {PF9, PF10, PG2, PF2},    // Driver4
    {PC13, PF0, PF1, PE4},    // Driver5
    {PE2, PE3, PD4, PE1},     // Driver6
    {PE6, PA14, PE0, PD3},    // Driver7 (dir PA14 is also the SWD clock)
};

// Endstop inputs STOP_0 .. STOP_7.
const uint32_t kEndstopPins[8] = {PG6, PG9, PG10, PG11, PG12, PG13, PG14, PG15};

// SPI bus shared by all TMC5160 slots (SPI1, also wired to the EXP2 header).
const uint32_t kSpiSck = PA5;
const uint32_t kSpiMiso = PA6;
const uint32_t kSpiMosi = PA7;

// Heaters and fans: driven off at startup so nothing heats or spins by accident, then the
// cooling fans are switched on.
const uint32_t kHeaterPins[] = {PA2, PA3, PB10, PB11, PA1};          // HE0..HE3, bed
const uint32_t kFanPins[] = {PA8, PE5, PD12, PD13, PD14, PD15};      // FAN0..FAN5
// The electronics' cooling fans, on from boot (2026-12-14): J50 = FAN0 (PA8) and
// J51 = FAN1 (PE5). Each fan's voltage (5 V / 12 V / VIN) is the jumper beside its header,
// not set here.
const uint32_t kCoolingFanPins[] = {PA8, PE5};

// =============================================================================================
// 3. Types
// =============================================================================================

// ----- Motion constants (D-05, protocol section 4) -----
const uint32_t kTickHz = 50000;                 // step interrupt rate
const uint32_t kUsPerTick = 1000000 / kTickHz;
const uint32_t kMaxRate = 40000;                // steps/s per joint; at most one step per tick
const uint32_t kQueueSize = 64;
const uint32_t kRampTicks = kTickHz / 10;       // 100 ms ramp down after a stop or underrun
const uint64_t kOneStep = 1ULL << 32;           // ramp speeds are in 1/2^32 steps per tick

// ----- Protocol constants -----
const int kProtocolVersion = 3;  // v2 added FOCUS; v3 the driver table from the PC
const uint32_t kWatchdogMs = 250;
const uint32_t kMinSegmentUs = 1000;
const uint32_t kMaxSegmentUs = 1000000;
const int kMaxLine = 120;
const int kMaxTokens = 12;  // HOMECFG with a seq: 12; SEG with a seq: 3 + kJointCount

// ----- Hardware constants -----
const uint32_t kPulseNs = 200;    // STEP high time; TMC5160/2209 need about 100 ns
const long kMaxSpinRate = 20000;  // steps/s; SPIN has no acceleration, keep it slow
const long kDefaultSpinRate = 400;
const long kMinStallCurrent = 50;  // mA, STALLSEEK's lowest current (reported in HELLO)
const uint8_t kVersion5160 = 0x30;
const uint8_t kVersion2209 = 0x21;

enum class State : uint8_t { kIdle, kRunning, kStopping, kHoming, kFault };

enum Event : uint8_t { kEventDone, kEventStopped, kEventUnderrun, kEventWatchdog, kEventCount };
const char* const kEventNames[kEventCount] = {"DONE", "STOPPED", "UNDERRUN", "WATCHDOG"};

struct Segment {
  int32_t target[kJointCount];
  uint32_t ticks;
  uint32_t seq;
};

struct JointLimits {
  int32_t min;
  int32_t max;
  uint32_t max_rate;  // steps/s
};

// What a bring-up command did, so the protocol can keep its state right.
enum class BringUpResult : uint8_t {
  kUnknown,    // not a bring-up command
  kDone,       // handled; it printed its own reply
  kDoneMoved,  // handled and moved motors outside the step generator: position is lost
};

// A STEP or DIR pin as GPIO register + bit, so the interrupt can set it with one store
// instead of digitalWrite().
struct FastPin {
  GPIO_TypeDef* port;
  uint32_t bit;
};

// ----- Homing (D-38, D-36): StallGuard into a hard stop; (D-40) to an optical gate -----
const uint32_t kHomeSettleMs = 60;        // StallGuard ignored this long after reaching speed
const uint32_t kUartSampleMs = 10;        // TMC2209: one StallGuard read over its UART ~6 ms
const uint32_t kMaxHomeAccel = 1000000;   // steps/s^2
const uint64_t kHomeMinRate = kOneStep * 100 / kTickHz;  // a ramped move's floor, 100 steps/s
const float kNoiseSigmas = 4.0f;          // a drop must also be this many noise sigmas deep
const uint16_t kMinBaseline = 30;         // a lower learned baseline is refused: sgt wrong, or
                                          // the joint started against the stop
const float kDriftDiv = 32.0f;            // the baseline follows slow drift, 1/32 a reading
const uint8_t kMaxTouches = 5;
const uint8_t kMaxFilter = 8;
const uint8_t kMaxLearn = 64;

// How a homing move ended.
enum HomeResult : uint8_t { kHomeMoving, kHomeArrived, kHomeStalled, kHomeNotFound, kHomeStopped };

// A joint's homing settings, all in steps: HOMECFG (the moves) and HOMESG (the StallGuard
// detection) or HOMEGATE (an optical gate), sent by arm_bridge from arm_config's arm.yaml
// `homing:`. For a gate, stop_pos is where the gate trips (gate_at), clearance the most the
// flag can block it (flag_width).
struct HomeConfig {
  bool set;           // HOMECFG received
  bool sgSet;         // HOMESG or HOMEGATE received (whichever came last decides `gate`)
  bool gate;          // HOMEGATE: home to the optical gate on the joint's STOP_n
  uint8_t blocked;    // gate: the pin's level (0/1) while the flag blocks the gate
  int8_t dir;         // +1 / -1: the way to the hard stop (or to the gate)
  uint32_t rate;      // the touches, steps/s
  uint32_t fastRate;  // the first search (finds the stop roughly)
  uint32_t accel;     // steps/s^2
  int32_t search;     // longest first search
  int32_t stopPos;    // the joint's position against the stop
  int32_t backoff;    // moved off the stop at the end
  int32_t clearance;  // moved away from the stop first (0: none)
  int32_t retouch;    // backed off before each touch
  int16_t sgt;        // TMC5160: SGT -64..63, sets the reading's range (higher = higher
                      // readings); TMC2209: SGTHRS 0..255, DIAG trips at SG <= 2 x SGTHRS
  uint16_t current;   // mA RMS while homing
  uint8_t dropPct;    // stall = the averaged reading this % under the baseline (0: off)
  uint8_t filter;     // readings averaged
  uint8_t confirm;    // averages in a row under the threshold
  uint8_t learn;      // readings that make the baseline
  uint8_t touches;    // slow approaches after the first search (0: that search alone)
  int32_t maxSpread;  // touches further apart than this: HOME_FAILED (0: no check)
};

// One driver's StallGuard readings during one approach: learn a baseline, then watch for a
// drop below it.
struct SgTrack {
  uint32_t n;      // readings learned
  float sum;
  float sumSq;
  float base;      // once learned
  float noise;     // standard deviation of the learned readings
  float thr;       // the current trip level
  uint16_t window[kMaxFilter];
  uint8_t filled;
  uint8_t next;
  uint8_t below;   // averages in a row under thr
};

// One single-joint move of the homing sequence, stepped by Motion::tick() while HOMING.
// The main loop fills it in while `result` is not kHomeMoving, then sets kHomeMoving; from
// then on only the interrupt writes it, apart from `stall` (the main loop saw a stall) and
// `diagArmed` (the main loop starts watching a pin: the TMC2209's DIAG, or a gate).
struct HomeMove {
  int joint = 0;
  int8_t dir = 1;
  bool toTarget = false;  // true: exactly `total` steps, ramped at both ends;
                          // false: a search, where `total` is only the cap
  int32_t total = 0;
  uint64_t target = 0;    // top speed, 1/2^32 steps per tick
  uint64_t accel = 0;     // speed change per tick, same units
  FastPin diag = {};
  bool diagLevel = true;  // the pin level that ends the move
  bool diagSoft = false;  // true (gates): note the position and slow down; false: stop at once
  volatile int32_t done = 0;
  volatile bool atSpeed = false;
  volatile bool stall = false;
  volatile bool diagArmed = false;
  volatile bool hard = false;  // ended by the DIAG pin (or the gate)
  volatile int32_t tripPos = 0;  // diagSoft: the joint's position when the pin tripped
  volatile bool stop = false;  // STOP arrived while HOMING (set by tick())
  volatile uint8_t result = kHomeArrived;
  // Interrupt only.
  uint64_t rate = 0;
  uint64_t phase = 0;
  int32_t rampSteps = 0;  // steps taken while speeding up: slow down when that many are left
  bool slowing = false;
  uint8_t slowResult = kHomeStopped;
};


// STOP_n index for a joint: the slot of its first driver in the driver table.
//
// Keep this (and every other function) below the type definitions above. The Arduino IDE
// inserts auto-generated prototypes just before the first function in the sketch, so a
// function placed above these types breaks the build ("'FastPin' does not name a type").
uint8_t jointEndstop(Joint j) {
  for (size_t d = 0; d < driverCount; ++d) {
    if (driverTable[d].joint == j) return driverTable[d].slot;
  }
  return 0;  // not reached once configured: every joint has a driver
}

// The step generator and segment queue.
//
// The main loop puts segments in the queue; tick(), called from the timer interrupt kTickHz
// times a second, plays them. Each segment moves every joint in a straight line to its
// target over a whole number of ticks, using Bresenham's line algorithm, so every joint lands
// exactly on its target at exactly the end of the segment.
//
// Thread rules (one interrupt, one main loop, no locks):
// - The queue is single producer (main loop) / single consumer (tick).
// - tick() only changes the state out of RUNNING and STOPPING; the main loop only changes
//   it out of IDLE, HOMING and FAULT. A stop is a request that tick() carries out.
// - tick() reports events by counting them; the main loop compares with what it has seen.
// - HOMING: tick() steps one HomeMove at a time and reports how it ended in its `result`;
//   the main loop (Protocol::pollHoming) starts the next move or ends homing.
class Motion {
 public:
  // ----- interrupt side -----
  void tick();

  // ----- main loop side -----
  State state() const { return state_; }
  void setState(State s) { state_ = s; }  // only out of IDLE, HOMING, FAULT
  bool stopPending() const { return stopRequest_ != kNoStop; }

  uint32_t freeSlots() const { return kQueueSize - (head_ - tail_); }
  bool queueEmpty() const { return head_ == tail_; }
  bool push(const Segment& s);  // false if full
  void markEnd() { ended_ = true; }

  // Ramp down to a stop and report `event` (kEventStopped or kEventWatchdog) when still.
  // While IDLE it only empties the queue.
  void requestStop(Event event);

  int32_t position(int joint) const { return position_[joint]; }
  void setPosition(const int32_t* steps);  // IDLE only
  uint32_t playingSeq() const { return playingSeq_; }

  void setLimits(const JointLimits* limits);  // the ramp-down never steps past these

  // Something else drove the DIR pins (a bring-up command): set them again before the
  // next step. IDLE only.
  void forgetDirections();

  // How many times `event` has happened since boot.
  uint32_t eventCount(Event event) const { return events_[event]; }

  // ----- homing (main loop side) -----
  void beginHoming();                  // IDLE -> HOMING, no move yet
  void endHoming(State next);          // HOMING -> IDLE or FAULT, once no move is going
  // Moves `joint` `steps` steps in `dir`, ramped at `accel`; toTarget false = the search.
  // Only while HOMING with no move going.
  void startHomeMove(int joint, int8_t dir, int32_t steps, bool toTarget, uint32_t rate,
                     uint32_t accel);
  uint8_t homeResult() const { return home_.result; }
  bool homeAtSpeed() const { return home_.atSpeed; }
  int32_t homeDone() const { return home_.done; }
  bool homeStopRequested() const { return home_.stop; }
  void homeStall() { home_.stall = true; }  // a stall seen: stop the move at once
  bool homeHard() const { return home_.hard; }  // the last move was ended by DIAG
  int32_t homeTripPos() const { return home_.tripPos; }  // where the gate tripped
  // From now on the interrupt ends the move when `pin` reads `level`: at once (TMC2209 DIAG,
  // level high), or soft (gates): note the position in tripPos and slow down to a stop.
  void armDiag(FastPin pin, bool level = true, bool soft = false) {
    home_.diag = pin;
    home_.diagLevel = level;
    home_.diagSoft = soft;
    barrier();
    home_.diagArmed = true;
  }
  bool diagArmed() const { return home_.diagArmed; }
  // Declares one joint's position. While HOMING with no move going.
  void setJointPosition(int joint, int32_t steps) { position_[joint] = steps; }

 private:
  static const uint8_t kNoStop = 0xFF;

  bool loadNext();
  void runTick();
  void rampTick();
  void homeTick();
  void startRamp(Event event);
  void finish(Event event);

  volatile State state_ = State::kIdle;

  Segment queue_[kQueueSize];
  volatile uint32_t head_ = 0;  // written by the main loop
  volatile uint32_t tail_ = 0;  // written by tick()
  volatile bool ended_ = false;
  volatile uint8_t stopRequest_ = kNoStop;
  volatile uint32_t events_[kEventCount] = {};

  volatile int32_t position_[kJointCount] = {};
  volatile uint32_t playingSeq_ = 0;
  JointLimits limits_[kJointCount] = {};

  // The segment being played.
  bool active_ = false;
  uint32_t ticks_ = 0;
  uint32_t elapsed_ = 0;
  uint32_t delta_[kJointCount] = {};  // |steps| this segment
  uint32_t error_[kJointCount] = {};  // Bresenham accumulators
  int8_t dir_[kJointCount] = {};      // +1 / -1
  // Speed at the end of the last segment, in 1/2^32 steps per tick, for the ramp down.
  uint64_t lastRate_[kJointCount] = {};

  // Ramp down.
  Event rampEvent_ = kEventStopped;
  uint32_t rampLeft_ = 0;
  uint64_t rampRate_[kJointCount] = {};
  uint64_t rampDecrement_[kJointCount] = {};
  uint64_t rampPhase_[kJointCount] = {};

  HomeMove home_;
};

// The serial protocol, v3: docs/control_system_decisions.md, section 4, plus DRIVER/COMMIT
// (docs/source_of_truth_plan.md, Phase 4).
class Protocol {
 public:
  // Runs one request line (modified in place) and writes the reply.
  void handleLine(char* line, uint32_t nowMs);

  // Call often from the main loop: sends events and runs the watchdog.
  void poll(uint32_t nowMs);

 private:
  typedef void (Protocol::*Handler)(const char* seq, int argc, char** argv);
  struct Command {
    const char* name;
    Handler handler;
  };
  static const Command kCommands[];

  void cmdHello(const char* seq, int argc, char** argv);
  void cmdDriver(const char* seq, int argc, char** argv);
  void cmdCommit(const char* seq, int argc, char** argv);
  void cmdLimits(const char* seq, int argc, char** argv);
  void cmdEnable(const char* seq, int argc, char** argv);
  void cmdDisable(const char* seq, int argc, char** argv);
  void cmdHome(const char* seq, int argc, char** argv);
  void cmdHomecfg(const char* seq, int argc, char** argv);
  void cmdHomesg(const char* seq, int argc, char** argv);
  void cmdHomegate(const char* seq, int argc, char** argv);
#if BENCH_TESTS
  void cmdSgscan(const char* seq, int argc, char** argv);
#endif
  void cmdSetpos(const char* seq, int argc, char** argv);
  void cmdSeg(const char* seq, int argc, char** argv);
  void cmdGo(const char* seq, int argc, char** argv);
  void cmdEnd(const char* seq, int argc, char** argv);
  void cmdStop(const char* seq, int argc, char** argv);
  void cmdStatus(const char* seq, int argc, char** argv);
  void cmdClear(const char* seq, int argc, char** argv);
  void cmdPing(const char* seq, int argc, char** argv);

#if BENCH_TESTS
  void switchJoints(const char* seq, int argc, char** argv, bool on);
#endif

  void ok(const char* seq, const char* extra = "");
  void err(const char* seq, const char* code, const char* message = "");
  bool needState(const char* seq, bool idle, bool running, bool fault);
  bool needReady(const char* seq);
  bool checkPending(char* message, size_t size) const;
  bool hasLimits() const;
  State visibleState() const;

  // Homing (D-38, D-36).
  enum class HomeStep : uint8_t {
    kNone, kClear, kFast, kRetreat, kTouch, kBackoff, kScan,
    kCheck, kReturn  // gates only: the polarity check after the first trip, and back
  };
  bool checkSg(const char* seq, int joint, int32_t sgt, int32_t current);
  bool checkHomeDrivers(const char* seq, int joint);
  void beginHome(int joint);
  void pollHoming();
  void startHomeStep(HomeStep step);
  void startApproach(int8_t dir, int32_t steps, bool toTarget, uint32_t rate);
  void watchStall();
  bool readSg(size_t d, int* sg, bool* hard);
  bool settleTouches();
  void markFound();
  void traceTouch();
  void finishHoming(uint8_t result);
  void finishScan(bool stalled);
  void stallSettings(bool on);
  // Gate homing (D-40).
  FastPin gatePin() const;
  bool gateBlocked() const;
  void startGateSearch(int8_t dir, int32_t steps, uint32_t rate, bool blocked);
  void pollGate(uint8_t result);

  // A joint's position is known once it is homed (HOME) or declared (SETPOS). `homed` = all
  // known. `found_`: the joints whose position came from HOME, since it was last lost.
  static const uint32_t kAllJoints = (1U << kJointCount) - 1;
  bool homed() const { return known_ == kAllJoints; }
  void forgetPositions() { known_ = found_ = 0; }

  DriverConfig pending_[kMaxDrivers] = {};  // DRIVER rows since the last HELLO or COMMIT
  size_t pendingCount_ = 0;
  bool limitsSet_[kJointCount] = {};
  JointLimits limits_[kJointCount] = {};
  HomeConfig homeConfig_[kJointCount] = {};  // HOMECFG since the last HELLO
  uint32_t known_ = 0;
  uint32_t found_ = 0;
  bool enabled_ = false;
  // The homing in progress (or SGSCAN).
  HomeStep homeStep_ = HomeStep::kNone;
  int homeJoint_ = 0;
  HomeConfig home_ = {};  // a copy: a HELLO meanwhile clears homeConfig_
  size_t sgDrivers_[kMaxDrivers] = {};
  size_t sgDriverCount_ = 0;
  DriverType sgType_ = DriverType::TMC5160;
  SgTrack track_[kMaxDrivers] = {};
  bool trace_ = false;     // `! SG` per reading, `! TOUCH` per stall
  bool scanStop_ = false;  // SGSCAN: end on the backstop
  uint8_t pass_ = 0;       // 0 = the first search (or a scan), 1.. = the touches
  uint8_t touchDone_ = 0;
  int32_t touchPos_[kMaxTouches] = {};
  int32_t median_ = 0;
  int32_t spread_ = 0;
  uint8_t hardCount_ = 0;  // stalls caught by the backstop rather than the drop
  const char* failReason_ = nullptr;
  int32_t searched_ = 0;   // steps the first search took
  float lastBase_ = -1;    // the last learned baseline and noise (first driver), for reports
  float lastNoise_ = -1;
  bool atSpeedSeen_ = false;
  bool backstopTrip_ = false;  // this approach was ended by the TMC5160 backstop
  int32_t lastTrip_ = 0;       // gate: where the last search tripped it
  bool gateChecked_ = false;   // gate: the clear stretch behind the gate was checked
  int32_t checkMoved_ = 0;     // gate: how far that check went (kReturn comes back)
  uint32_t atSpeedMs_ = 0;
  int32_t lastSampleDone_ = 0;
  uint32_t lastSampleMs_ = 0;
  int32_t lastTarget_[kJointCount] = {};  // end of the last queued segment
  uint32_t usRemainder_ = 0;              // segment time not yet turned into ticks
  uint32_t lastRxMs_ = 0;
  uint32_t seenEvents_[kEventCount] = {};
};

// ----- Globals -----
Motion motion;
Protocol protocol;
// Created in setup(): its constructor sets up the timer, which must wait for the clocks.
HardwareTimer* stepTimer = nullptr;

FastPin stepPins[kMaxDrivers];
FastPin dirPins[kMaxDrivers];
uint32_t pulseCycles = 0;            // CPU cycles a STEP pin stays high
volatile uint32_t tickMaxCycles = 0;  // longest step interrupt since boot (INFO)

// Only the entry matching each driver's type is set.
TMC5160Stepper* spiDrivers[kMaxDrivers] = {};
TMC2209Stepper* uartDrivers[kMaxDrivers] = {};
SoftwareSerial* uartPorts[kMaxDrivers] = {};
bool driverEnabled[kMaxDrivers] = {};

char line[kMaxLine + 1];
size_t lineLength = 0;
bool lineTooLong = false;

// Defined in section 4. Declared here so Arduino's generated prototype keeps C linkage.
extern "C" void SystemClock_Config(void);

// Writes formatted text to the USB serial port.
void say(const char* format, ...) __attribute__((format(printf, 1, 2)));
void say(const char* format, ...) {
  char buffer[320];
  va_list args;
  va_start(args, format);
  int n = vsnprintf(buffer, sizeof(buffer), format, args);
  va_end(args);
  if (n > 0) {
    Serial.write(reinterpret_cast<const uint8_t*>(buffer),
                 n < static_cast<int>(sizeof(buffer)) ? n : sizeof(buffer) - 1);
  }
}

// =============================================================================================
// 4. Hardware
// =============================================================================================

// Disables every driver slot, turns heaters and the spare fans off, the cooling fans on
// (kCoolingFanPins), and sets up the endstop inputs. First thing in setup().
void makeSafe() {
  for (const DriverSlotPins& slot : kSlotPins) {
    digitalWrite(slot.enable, HIGH);  // set the level before switching to output: no glitch
    pinMode(slot.enable, OUTPUT);
  }
  for (uint32_t pin : kHeaterPins) {
    digitalWrite(pin, LOW);
    pinMode(pin, OUTPUT);
  }
  for (uint32_t pin : kFanPins) {
    digitalWrite(pin, LOW);
    pinMode(pin, OUTPUT);
  }
  for (uint32_t pin : kCoolingFanPins) {
    digitalWrite(pin, HIGH);  // the cooling fans (J50 = FAN0, J51 = FAN1): always on
  }
  // Pulled up so a disconnected optical endstop reads as triggered (D-24).
  for (uint32_t pin : kEndstopPins) {
    pinMode(pin, INPUT_PULLUP);
  }
}

FastPin fastPin(uint32_t pin) {
  FastPin p = {digitalPinToPort(pin), STM_GPIO_PIN(digitalPinToPinName(pin))};
  return p;
}

inline void setPin(const FastPin& p) { p.port->BSRR = p.bit; }
inline void clearPin(const FastPin& p) { p.port->BSRR = p.bit << 16; }

inline uint32_t cycleCount() { return DWT->CYCCNT; }

// The CPU cycle counter times the step pulse and the step interrupt. In setup().
void beginCycleCounter() {
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  pulseCycles = SystemCoreClock / 1000000 * kPulseNs / 1000;
}

// Sets up the step/dir/CS pins and the SPI and UART links for the committed driver table.
// Runs once, at the first COMMIT; until then no step, dir, CS or UART pin is touched. Does
// not talk to the drivers: they only answer when motor power is on.
void beginDrivers() {
  SPI.setSCLK(kSpiSck);
  SPI.setMISO(kSpiMiso);
  SPI.setMOSI(kSpiMosi);

  for (size_t i = 0; i < driverCount; ++i) {
    const DriverConfig& c = driverTable[i];
    const DriverSlotPins& p = kSlotPins[c.slot];
    digitalWrite(p.step, LOW);
    pinMode(p.step, OUTPUT);
    pinMode(p.dir, OUTPUT);
    stepPins[i] = fastPin(p.step);
    dirPins[i] = fastPin(p.dir);

    if (c.type == DriverType::TMC5160) {
      // Every chip select must be high before the shared SPI bus is used.
      digitalWrite(p.cs_uart, HIGH);
      pinMode(p.cs_uart, OUTPUT);
      spiDrivers[i] = new TMC5160Stepper(p.cs_uart, kRSense5160);
    } else {
      uartPorts[i] = new SoftwareSerial(p.cs_uart, p.cs_uart);  // same pin: half duplex
      uartPorts[i]->begin(kTmc2209Baud);
      uartDrivers[i] = new TMC2209Stepper(uartPorts[i], kRSense2209, 0);
    }
  }
  SPI.begin();
}

uint8_t configure5160(TMC5160Stepper& d, const DriverConfig& c) {
  d.begin();
  d.toff(3);
  d.blank_time(24);
  d.en_pwm_mode(false);  // SpreadCycle (D-37)
  d.rms_current(c.run_current_ma);
  d.microsteps(c.microsteps);
  d.intpol(true);  // smooth each step into 256 microsteps (D-37)
  return d.version();
}

uint8_t configure2209(TMC2209Stepper& d, SoftwareSerial& port, const DriverConfig& c) {
  port.listen();  // only one software UART can receive at a time
  d.begin();
  d.pdn_disable(true);       // the PDN_UART pin is used for UART, not power-down
  d.mstep_reg_select(true);  // microsteps from the register, not the MS pins
  d.I_scale_analog(false);   // current from the register, not the VREF potentiometer
  d.toff(3);
  d.blank_time(24);
  d.en_spreadCycle(false);  // StealthChop (D-37)
  d.pwm_autoscale(true);
  d.rms_current(c.run_current_ma);
  d.microsteps(c.microsteps);
  d.intpol(true);  // smooth each step into 256 microsteps (D-37)
  return d.version();
}

// Writes the settings to every driver and checks that each one answers with its version.
// Prints one line per driver. Returns true if all answered.
// Drivers lose their settings when motor power goes off, so run this again after.
bool configureDrivers() {
  bool allOk = true;
  for (size_t i = 0; i < driverCount; ++i) {
    const DriverConfig& c = driverTable[i];
    uint8_t version;
    uint8_t expected;
    if (c.type == DriverType::TMC5160) {
      version = configure5160(*spiDrivers[i], c);
      expected = kVersion5160;
    } else {
      version = configure2209(*uartDrivers[i], *uartPorts[i], c);
      expected = kVersion2209;
    }
    bool ok = version == expected;
    allOk = allOk && ok;
    say("DRIVER %s slot=%u type=%s version=0x%02X %s\n", c.name, c.slot,
        c.type == DriverType::TMC5160 ? "TMC5160" : "TMC2209", version,
        ok ? "ok" : "NO ANSWER (motor power off, wrong jumpers, or wrong slot?)");
  }
  return allOk;
}

// ENABLE / DISABLE switch every driver at once.
void setDriversEnabled(bool on) {
  for (size_t d = 0; d < driverCount; ++d) {
    digitalWrite(kSlotPins[driverTable[d].slot].enable, on ? LOW : HIGH);
    driverEnabled[d] = on;
  }
}

#if BENCH_TESTS
// Bench build: power single joints (ENABLE/DISABLE <joint>...). Bit j of `mask` = joint j; a
// joint with two drivers (Z) switches both.
void setJointsEnabled(uint32_t mask, bool on) {
  for (size_t d = 0; d < driverCount; ++d) {
    if (mask & (1U << driverTable[d].joint)) {
      digitalWrite(kSlotPins[driverTable[d].slot].enable, on ? LOW : HIGH);
      driverEnabled[d] = on;
    }
  }
}

// True if every driver of the joint is on.
bool jointPowered(int joint) {
  if (!driversConfigured) {
    return false;
  }
  for (size_t d = 0; d < driverCount; ++d) {
    if (driverTable[d].joint == joint && !driverEnabled[d]) {
      return false;
    }
  }
  return true;
}

bool anyDriverEnabled() {
  for (bool on : driverEnabled) {
    if (on) {
      return true;
    }
  }
  return false;
}
#endif

// Called from the step interrupt (and SPIN). Always before the stepPulse() that uses it.
void setDirection(int joint, bool forward) {
  for (size_t d = 0; d < driverCount; ++d) {
    if (driverTable[d].joint == joint) {
      if (forward != driverTable[d].invert_dir) {
        setPin(dirPins[d]);
      } else {
        clearPin(dirPins[d]);
      }
    }
  }
}

// One step to every joint whose bit is set in `mask`.
void stepPulse(uint32_t mask) {
  for (size_t d = 0; d < driverCount; ++d) {
    if (mask & (1U << driverTable[d].joint)) {
      setPin(stepPins[d]);
    }
  }
  uint32_t start = cycleCount();
  while (cycleCount() - start < pulseCycles) {
  }
  for (size_t d = 0; d < driverCount; ++d) {
    if (mask & (1U << driverTable[d].joint)) {
      clearPin(stepPins[d]);
    }
  }
}

// Clock setup for the Octopus's 12 MHz crystal. Replaces the generic F446ZE variant's
// SystemClock_Config (declared weak), which runs from the internal 16 MHz oscillator.
//
//   12 MHz HSE / 6 = 2 MHz  ->  x180 = 360 MHz VCO  ->  /2 = 180 MHz CPU (the chip's maximum)
//   AHB 180 MHz, APB1 45 MHz, APB2 90 MHz (timer clocks 90 / 180 MHz)
//   USB 48 MHz from the second PLL (PLLSAI): 2 MHz x96 = 192 MHz VCO, /4 = 48 MHz
//
// The INFO command prints the resulting frequency; it should read sysclk=180000000.
extern "C" void SystemClock_Config(void) {
  RCC_OscInitTypeDef osc = {};
  RCC_ClkInitTypeDef clk = {};
  RCC_PeriphCLKInitTypeDef periph = {};

  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  osc.HSEState = RCC_HSE_ON;  // a crystal, not an external clock (no bypass)
  osc.PLL.PLLState = RCC_PLL_ON;
  osc.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  osc.PLL.PLLM = 6;
  osc.PLL.PLLN = 180;
  osc.PLL.PLLP = RCC_PLLP_DIV2;
  osc.PLL.PLLQ = 8;  // unused (USB runs from PLLSAI)
  osc.PLL.PLLR = 2;  // unused
  if (HAL_RCC_OscConfig(&osc) != HAL_OK) {
    Error_Handler();
  }

  // 180 MHz needs the regulator's over-drive mode (above 168 MHz).
  if (HAL_PWREx_EnableOverDrive() != HAL_OK) {
    Error_Handler();
  }

  clk.ClockType =
      RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
  clk.APB1CLKDivider = RCC_HCLK_DIV4;
  clk.APB2CLKDivider = RCC_HCLK_DIV2;
  if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_5) != HAL_OK) {  // 5 wait states at 180 MHz, 3.3 V
    Error_Handler();
  }

  periph.PeriphClockSelection = RCC_PERIPHCLK_CLK48;
  periph.PLLSAI.PLLSAIM = 6;
  periph.PLLSAI.PLLSAIN = 96;
  periph.PLLSAI.PLLSAIP = RCC_PLLSAIP_DIV4;
  periph.PLLSAI.PLLSAIQ = 2;  // unused
  periph.PLLSAIDivQ = 1;      // unused
  periph.Clk48ClockSelection = RCC_CLK48CLKSOURCE_PLLSAIP;
  if (HAL_RCCEx_PeriphCLKConfig(&periph) != HAL_OK) {
    Error_Handler();
  }
}

// =============================================================================================
// 5. Motion
// =============================================================================================

// Publish a queue slot only after its contents are written (and read it only after).
inline void barrier() { __sync_synchronize(); }

bool Motion::push(const Segment& s) {
  if (head_ - tail_ >= kQueueSize) {
    return false;
  }
  queue_[head_ % kQueueSize] = s;
  barrier();
  head_ = head_ + 1;
  return true;
}

void Motion::requestStop(Event event) {
  if (state_ == State::kIdle) {
    // tick() leaves the queue alone while IDLE, so it's safe to empty it here.
    tail_ = head_;
    ended_ = false;
  } else {
    stopRequest_ = event;
  }
}

void Motion::setPosition(const int32_t* steps) {
  for (int j = 0; j < kJointCount; ++j) {
    position_[j] = steps[j];
  }
}

void Motion::setLimits(const JointLimits* limits) {
  for (int j = 0; j < kJointCount; ++j) {
    limits_[j] = limits[j];
  }
}

void Motion::forgetDirections() {
  for (int j = 0; j < kJointCount; ++j) {
    dir_[j] = 0;
  }
}

void Motion::tick() {
  // Take a stop request in any state, so a stale one can't fire after the next GO.
  uint8_t stop = stopRequest_;
  if (stop != kNoStop) {
    stopRequest_ = kNoStop;
    if (state_ == State::kRunning) {
      startRamp(static_cast<Event>(stop));
    } else if (state_ == State::kHoming) {
      home_.stop = true;  // homeTick() slows down; the main loop reports STOPPED
    } else if (state_ != State::kStopping) {
      // Finished on its own in the same moment; still answer the STOP.
      events_[stop] = events_[stop] + 1;
    }
  }
  if (state_ == State::kRunning) {
    runTick();
  } else if (state_ == State::kStopping) {
    rampTick();
  } else if (state_ == State::kHoming) {
    homeTick();
  }
}

void Motion::beginHoming() {
  home_.result = kHomeArrived;  // no move going
  home_.stop = false;
  stopRequest_ = kNoStop;
  state_ = State::kHoming;
}

void Motion::endHoming(State next) {
  forgetDirections();  // homing drove the DIR pins itself
  state_ = next;
}

void Motion::startHomeMove(int joint, int8_t dir, int32_t steps, bool toTarget, uint32_t rate,
                           uint32_t accel) {
  HomeMove& m = home_;
  m.joint = joint;
  m.dir = dir;
  m.toTarget = toTarget;
  m.total = steps;
  m.target = static_cast<uint64_t>(rate) * kOneStep / kTickHz;
  m.accel = static_cast<uint64_t>(accel) * kOneStep / kTickHz / kTickHz;
  if (m.accel == 0) {
    m.accel = 1;
  }
  m.done = 0;
  m.atSpeed = false;
  m.stall = false;
  m.diagArmed = false;
  m.hard = false;
  m.rate = 0;
  m.phase = 0;
  m.rampSteps = 0;
  m.slowing = false;
  m.slowResult = kHomeStopped;
  setDirection(joint, dir > 0);  // the first step is several ticks away: setup time enough
  barrier();
  m.result = kHomeMoving;
}

// One tick of the homing move: speed up to `target`, then
//   - toTarget: slow down for the last `rampSteps` steps and stop exactly at `total`;
//   - search: stop at once on a stall (the main loop's StallGuard watch, or the TMC2209's
//     DIAG pin once armed), or slow down to a stop after `total` steps (not found). A gate
//     (armed soft) notes where it tripped and slows down: the gate's flag can be passed.
// STOP slows either to a stop. Soft limits don't apply: the stop is past them.
void Motion::homeTick() {
  HomeMove& m = home_;
  if (m.result != kHomeMoving) {
    return;
  }
  if (m.stall) {
    m.result = kHomeStalled;
    return;
  }
  if (m.diagArmed && !m.hard && ((m.diag.port->IDR & m.diag.bit) != 0) == m.diagLevel) {
    m.hard = true;  // TMC2209 DIAG (a stall), or the gate
    if (!m.diagSoft) {
      m.result = kHomeStalled;
      return;
    }
    m.tripPos = position_[m.joint];
    m.slowing = true;
    m.slowResult = kHomeStalled;
  }
  if (m.stop && !m.slowing) {
    m.slowing = true;
    m.slowResult = kHomeStopped;
  }
  bool speedingUp = false;
  if (m.slowing) {
    if (m.rate <= m.accel) {
      m.rate = 0;
      m.result = m.slowResult;
      return;
    }
    m.rate -= m.accel;
  } else if (m.toTarget && m.total - m.done <= m.rampSteps) {
    m.rate = m.rate > m.accel + kHomeMinRate ? m.rate - m.accel : kHomeMinRate;
  } else if (m.rate < m.target) {
    m.rate = m.target - m.rate > m.accel ? m.rate + m.accel : m.target;
    speedingUp = true;
    if (m.rate == m.target) {
      m.atSpeed = true;
    }
  }
  m.phase += m.rate;
  if (m.phase < kOneStep) {
    return;
  }
  m.phase -= kOneStep;
  stepPulse(1U << m.joint);
  position_[m.joint] = position_[m.joint] + m.dir;
  m.done = m.done + 1;
  if (speedingUp) {
    ++m.rampSteps;
  }
  if (m.done >= m.total) {
    if (m.toTarget) {
      m.rate = 0;
      m.result = kHomeArrived;
    } else if (!m.slowing) {
      m.slowing = true;
      m.slowResult = kHomeNotFound;
    }
  }
}

bool Motion::loadNext() {
  if (head_ == tail_) {
    if (ended_) {
      ended_ = false;
      finish(kEventDone);
    } else {
      startRamp(kEventUnderrun);
    }
    return false;
  }
  barrier();
  const Segment& s = queue_[tail_ % kQueueSize];
  ticks_ = s.ticks;
  elapsed_ = 0;
  playingSeq_ = s.seq;
  for (int j = 0; j < kJointCount; ++j) {
    int32_t d = s.target[j] - position_[j];
    if (d != 0) {
      int8_t dir = d > 0 ? 1 : -1;
      if (dir != dir_[j]) {
        setDirection(j, dir > 0);
        dir_[j] = dir;
      }
    }
    delta_[j] = static_cast<uint32_t>(d >= 0 ? d : -d);
    error_[j] = ticks_ / 2;  // centres the steps in their tick windows
    lastRate_[j] = (static_cast<uint64_t>(delta_[j]) << 32) / ticks_;
  }
  barrier();
  tail_ = tail_ + 1;
  active_ = true;
  return true;
}

void Motion::runTick() {
  if (!active_ && !loadNext()) {
    return;
  }
  uint32_t mask = 0;
  for (int j = 0; j < kJointCount; ++j) {
    error_[j] += delta_[j];
    if (error_[j] >= ticks_) {
      error_[j] -= ticks_;
      position_[j] = position_[j] + dir_[j];
      mask |= 1U << j;
    }
  }
  if (mask) {
    stepPulse(mask);
  }
  if (++elapsed_ >= ticks_) {
    active_ = false;  // the next tick loads the next segment, so no tick is lost
  }
}

void Motion::startRamp(Event event) {
  // Each joint keeps going the way it was, slowing linearly to 0 over kRampTicks: an
  // abrupt stop at speed would make the motors skip steps.
  for (int j = 0; j < kJointCount; ++j) {
    rampRate_[j] = lastRate_[j];
    rampDecrement_[j] = lastRate_[j] / kRampTicks;
    rampPhase_[j] = 0;
    lastRate_[j] = 0;
  }
  active_ = false;
  tail_ = head_;
  ended_ = false;
  playingSeq_ = 0;
  rampEvent_ = event;
  rampLeft_ = kRampTicks;
  state_ = State::kStopping;
}

void Motion::rampTick() {
  uint32_t mask = 0;
  for (int j = 0; j < kJointCount; ++j) {
    uint64_t rate = rampRate_[j];
    if (rate == 0) {
      continue;
    }
    rampPhase_[j] += rate;
    if (rampPhase_[j] >= kOneStep) {
      rampPhase_[j] -= kOneStep;
      int32_t next = position_[j] + dir_[j];
      if (next >= limits_[j].min && next <= limits_[j].max) {  // never past a soft limit
        position_[j] = next;
        mask |= 1U << j;
      }
    }
    rampRate_[j] = rate > rampDecrement_[j] ? rate - rampDecrement_[j] : 0;
  }
  if (mask) {
    stepPulse(mask);
  }
  if (--rampLeft_ == 0) {
    // A SEG the main loop added just as the ramp started would still be queued.
    tail_ = head_;
    finish(rampEvent_);
  }
}

void Motion::finish(Event event) {
  active_ = false;
  playingSeq_ = 0;
  for (int j = 0; j < kJointCount; ++j) {
    lastRate_[j] = 0;
  }
  state_ = State::kIdle;
  events_[event] = events_[event] + 1;
}

#if BENCH_TESTS
// STALLSEEK (section 7): one joint at a constant rate until its driver's DIAG pin reports a
// stall or it has gone `total` steps. Stepped from the interrupt so the main loop is free to
// read StallGuard over the slow driver UART meanwhile. The main loop fills it in while
// `active` is false, then sets `active`; only the interrupt clears it, except to abort.
struct StallSeek {
  volatile bool active = false;
  volatile bool stalled = false;
  volatile int32_t done = 0;  // steps taken
  int32_t total = 0;
  uint64_t rate = 0;          // 1/2^32 steps per tick
  uint64_t phase = 0;
  uint32_t ticks = 0;
  uint32_t ignoreTicks = 0;   // StallGuard reads wrong while starting: ignore DIAG this long
  uint32_t stepMask = 0;
  FastPin diag = {};
};
StallSeek stallSeek;

void stallSeekTick() {
  StallSeek& s = stallSeek;
  if (!s.active) {
    return;
  }
  ++s.ticks;
  if (s.ticks > s.ignoreTicks && (s.diag.port->IDR & s.diag.bit)) {
    s.stalled = true;
    s.active = false;
    return;
  }
  s.phase += s.rate;
  if (s.phase >= kOneStep) {
    s.phase -= kOneStep;
    stepPulse(s.stepMask);
    s.done = s.done + 1;
    if (s.done >= s.total) {
      s.active = false;
    }
  }
}
#endif

// The step interrupt, kTickHz times a second.
void onStepTimer() {
  uint32_t start = cycleCount();
  motion.tick();
#if BENCH_TESTS
  stallSeekTick();
#endif
  uint32_t cycles = cycleCount() - start;
  if (cycles > tickMaxCycles) {
    tickMaxCycles = cycles;
  }
}

// =============================================================================================
// 6. Protocol
// =============================================================================================

BringUpResult bringUpCommand(const char* seq, const char* command, int argc, char** argv);

const char* stateName(State s) {
  switch (s) {
    case State::kIdle: return "IDLE";
    case State::kRunning: return "RUNNING";
    case State::kStopping: return "STOPPING";
    case State::kHoming: return "HOMING";
    case State::kFault: return "FAULT";
  }
  return "?";
}

bool isNumber(const char* s) {
  if (*s == '-' || *s == '+') {
    ++s;
  }
  if (!*s) {
    return false;
  }
  for (; *s; ++s) {
    if (!isdigit(static_cast<unsigned char>(*s))) {
      return false;
    }
  }
  return true;
}

// Parses `count` whole numbers that fit in an int32. False if any doesn't.
bool parseInts(char** argv, int count, int32_t* values) {
  for (int i = 0; i < count; ++i) {
    if (!isNumber(argv[i])) {
      return false;
    }
    errno = 0;
    long long v = strtoll(argv[i], nullptr, 10);
    if (errno || v < INT32_MIN || v > INT32_MAX) {
      return false;
    }
    values[i] = static_cast<int32_t>(v);
  }
  return true;
}

// Index into kJointNames, or -1.
int parseJoint(const char* name) {
  for (int j = 0; j < kJointCount; ++j) {
    if (strcmp(name, kJointNames[j]) == 0) {
      return j;
    }
  }
  return -1;
}

const Protocol::Command Protocol::kCommands[] = {
    {"HELLO", &Protocol::cmdHello},   {"LIMITS", &Protocol::cmdLimits},
    {"ENABLE", &Protocol::cmdEnable}, {"DISABLE", &Protocol::cmdDisable},
    {"HOME", &Protocol::cmdHome},     {"SETPOS", &Protocol::cmdSetpos},
    {"SEG", &Protocol::cmdSeg},       {"GO", &Protocol::cmdGo},
    {"END", &Protocol::cmdEnd},       {"STOP", &Protocol::cmdStop},
    {"STATUS", &Protocol::cmdStatus}, {"CLEAR", &Protocol::cmdClear},
    {"PING", &Protocol::cmdPing},     {"DRIVER", &Protocol::cmdDriver},
    {"COMMIT", &Protocol::cmdCommit}, {"HOMECFG", &Protocol::cmdHomecfg},
    {"HOMESG", &Protocol::cmdHomesg}, {"HOMEGATE", &Protocol::cmdHomegate},
#if BENCH_TESTS
    {"SGSCAN", &Protocol::cmdSgscan},
#endif
};

void Protocol::handleLine(char* line, uint32_t nowMs) {
  lastRxMs_ = nowMs;  // any line feeds the watchdog
  for (char* p = line; *p; ++p) {
    *p = static_cast<char>(toupper(static_cast<unsigned char>(*p)));
  }
  char* tokens[kMaxTokens];
  int count = 0;
  for (char* t = strtok(line, " \t\r\n"); t; t = strtok(nullptr, " \t\r\n")) {
    if (count == kMaxTokens) {
      err("-", "BAD_ARGS", "too many arguments");
      return;
    }
    tokens[count++] = t;
  }
  if (count == 0) {
    return;
  }
  const char* seq = "-";
  int first = 0;
  if (isdigit(static_cast<unsigned char>(tokens[0][0])) && isNumber(tokens[0])) {
    seq = tokens[0];
    first = 1;
  }
  if (first == count) {
    err(seq, "BAD_CMD", "no command");
    return;
  }
  const char* command = tokens[first];
  int argc = count - first - 1;
  char** argv = tokens + first + 1;

  for (const Command& c : kCommands) {
    if (strcmp(command, c.name) == 0) {
      (this->*c.handler)(seq, argc, argv);
      return;
    }
  }
  if (motion.state() == State::kIdle) {
    BringUpResult r = bringUpCommand(seq, command, argc, argv);
    if (r != BringUpResult::kUnknown) {
      motion.forgetDirections();
      if (r == BringUpResult::kDoneMoved) {
        forgetPositions();
      }
      return;
    }
  }
  err(seq, "BAD_CMD", "unknown command, or not allowed while moving");
}

void Protocol::poll(uint32_t nowMs) {
  pollHoming();  // no watchdog while homing: every move of it has an end of its own
  if (motion.state() == State::kRunning && !motion.stopPending() &&
      nowMs - lastRxMs_ > kWatchdogMs) {
    motion.requestStop(kEventWatchdog);
  }
  for (int e = 0; e < kEventCount; ++e) {
    uint32_t count = motion.eventCount(static_cast<Event>(e));
    while (seenEvents_[e] != count) {
      ++seenEvents_[e];
      say("! %s\n", kEventNames[e]);
    }
  }
}

// ----- helpers -----

void Protocol::ok(const char* seq, const char* extra) {
  say("%s OK q=%lu%s%s\n", seq, static_cast<unsigned long>(motion.freeSlots()),
      *extra ? " " : "", extra);
}

void Protocol::err(const char* seq, const char* code, const char* message) {
  say("%s ERR %s q=%lu%s%s\n", seq, code, static_cast<unsigned long>(motion.freeSlots()),
      *message ? " " : "", message);
}

State Protocol::visibleState() const {
  State s = motion.state();
  return (s == State::kRunning && motion.stopPending()) ? State::kStopping : s;
}

bool Protocol::needState(const char* seq, bool idle, bool running, bool fault) {
  State s = visibleState();
  if ((s == State::kIdle && idle) || (s == State::kRunning && running) ||
      (s == State::kFault && fault)) {
    return true;
  }
  char message[40];
  snprintf(message, sizeof(message), "not allowed while %s", stateName(s));
  err(seq, "BAD_STATE", message);
  return false;
}

// NOT_CONFIGURED until a driver table is committed. Checked before NO_LIMITS.
bool needConfigured(const char* seq) {
  if (driversConfigured) {
    return true;
  }
  say("%s ERR NOT_CONFIGURED q=%lu send the driver table (DRIVER ..., COMMIT) first\n", seq,
      static_cast<unsigned long>(motion.freeSlots()));
  return false;
}

bool Protocol::hasLimits() const {
  for (bool set : limitsSet_) {
    if (!set) {
      return false;
    }
  }
  return true;
}

bool Protocol::needReady(const char* seq) {
  if (!hasLimits()) {
    err(seq, "NO_LIMITS", "send LIMITS for every joint first");
  } else if (!homed()) {
    err(seq, "NOT_HOMED", "home first");
  } else if (!enabled_) {
    err(seq, "DISABLED", "drivers are off");
  } else {
    return true;
  }
  return false;
}

// ----- commands -----

void Protocol::cmdHello(const char* seq, int, char**) {
  // A new session: stop whatever the last one left running, and forget its limits.
  State s = motion.state();
  if (s == State::kRunning || s == State::kIdle || s == State::kHoming) {
    motion.requestStop(kEventStopped);
  }
  for (bool& set : limitsSet_) {
    set = false;
  }
  for (HomeConfig& h : homeConfig_) {
    h.set = h.sgSet = false;
  }
  pendingCount_ = 0;  // an uncommitted table; a committed one stays
  // The board's caps, so the PC doesn't keep its own copy of them.
  // homing=stall,gate: HOMECFG + HOMESG (StallGuard, D-38) or HOMEGATE (optical gate, D-40).
  char extra[240];
  int n = snprintf(extra, sizeof(extra),
                   "proto=%d fw=%s queue=%lu max_rate=%lu max_spin_rate=%ld watchdog_ms=%lu "
                   "min_seg_us=%lu max_seg_us=%lu min_stall_ma=%ld configured=%d homing=stall,gate "
                   "joints=",
                   kProtocolVersion, kFirmwareVersion, static_cast<unsigned long>(kQueueSize),
                   static_cast<unsigned long>(kMaxRate), kMaxSpinRate,
                   static_cast<unsigned long>(kWatchdogMs),
                   static_cast<unsigned long>(kMinSegmentUs),
                   static_cast<unsigned long>(kMaxSegmentUs), kMinStallCurrent,
                   driversConfigured);
  for (int j = 0; j < kJointCount; ++j) {
    n += snprintf(extra + n, sizeof(extra) - n, j ? ",%s" : "%s", kJointNames[j]);
  }
  ok(seq, extra);
}

// DRIVER <name> <joint> <slot> <5160|2209> <invert 0|1> <current_ma> <microsteps>
// Adds a row to the pending driver table; COMMIT checks the whole table and applies it.
void Protocol::cmdDriver(const char* seq, int argc, char** argv) {
  if (!needState(seq, true, false, true)) {
    return;
  }
  const char* usage = "DRIVER <name> <joint> <slot> <5160|2209> <invert 0|1> <current_ma> <usteps>";
  int joint = argc == 7 ? parseJoint(argv[1]) : -1;
  int32_t v[4];
  if (joint < 0 || !parseInts(argv + 2, 1, v) || !parseInts(argv + 4, 3, v + 1)) {
    err(seq, "BAD_ARGS", usage);
    return;
  }
  DriverConfig c = {};
  size_t len = strlen(argv[0]);
  bool nameOk = len > 0 && len < kDriverNameSize;
  for (size_t i = 0; nameOk && i < len; ++i) {
    nameOk = isalnum(static_cast<unsigned char>(argv[0][i]));
  }
  if (!nameOk) {
    err(seq, "BAD_ARGS", "name: 1..7 letters or digits");
    return;
  }
  memcpy(c.name, argv[0], len + 1);
  if (strcmp(argv[3], "5160") == 0 || strcmp(argv[3], "TMC5160") == 0) {
    c.type = DriverType::TMC5160;
  } else if (strcmp(argv[3], "2209") == 0 || strcmp(argv[3], "TMC2209") == 0) {
    c.type = DriverType::TMC2209;
  } else {
    err(seq, "BAD_ARGS", "type: 5160 or 2209");
    return;
  }
  int32_t slot = v[0], invert = v[1], current = v[2], microsteps = v[3];
  uint16_t maxCurrent = c.type == DriverType::TMC5160 ? kMaxCurrent5160 : kMaxCurrent2209;
  char message[64];
  if (slot < 0 || slot > 7 || (invert != 0 && invert != 1)) {
    err(seq, "BAD_ARGS", "slot 0..7, invert 0 or 1");
    return;
  }
  if (current < kMinCurrent || current > maxCurrent) {
    snprintf(message, sizeof(message), "current %u..%u mA for this driver",
             static_cast<unsigned>(kMinCurrent), static_cast<unsigned>(maxCurrent));
    err(seq, "BAD_ARGS", message);
    return;
  }
  if (microsteps < 1 || microsteps > 256 || (microsteps & (microsteps - 1)) != 0) {
    err(seq, "BAD_ARGS", "microsteps: a power of two 1..256");
    return;
  }
  if (pendingCount_ == kMaxDrivers) {
    err(seq, "BAD_ARGS", "at most 8 drivers; HELLO starts a new table");
    return;
  }
  c.joint = static_cast<Joint>(joint);
  c.slot = static_cast<uint8_t>(slot);
  c.invert_dir = invert == 1;
  c.run_current_ma = static_cast<uint16_t>(current);
  c.microsteps = static_cast<uint16_t>(microsteps);
  pending_[pendingCount_++] = c;
  ok(seq);
}

// The rules for the whole table (arm_config checks the same ones). False with a message if
// one is broken.
bool Protocol::checkPending(char* message, size_t size) const {
  for (size_t i = 0; i < pendingCount_; ++i) {
    const DriverConfig& a = pending_[i];
    for (size_t k = 0; k < i; ++k) {
      const DriverConfig& b = pending_[k];
      if (a.slot == b.slot) {
        snprintf(message, size, "%s and %s both on slot %u", b.name, a.name, a.slot);
        return false;
      }
      if (strcmp(a.name, b.name) == 0) {
        snprintf(message, size, "two drivers named %s", a.name);
        return false;
      }
      if (a.joint == b.joint &&
          (a.run_current_ma != b.run_current_ma || a.microsteps != b.microsteps)) {
        snprintf(message, size, "%s and %s: same current and microsteps on one joint", b.name,
                 a.name);
        return false;
      }
    }
  }
  for (int j = 0; j < kJointCount; ++j) {
    bool found = false;
    for (size_t i = 0; i < pendingCount_ && !found; ++i) {
      found = pending_[i].joint == j;
    }
    if (!found) {
      snprintf(message, size, "%s has no driver", kJointNames[j]);
      return false;
    }
  }
  return true;
}

bool sameDriver(const DriverConfig& a, const DriverConfig& b) {
  return strcmp(a.name, b.name) == 0 && a.joint == b.joint && a.slot == b.slot &&
         a.type == b.type && a.invert_dir == b.invert_dir &&
         a.run_current_ma == b.run_current_ma && a.microsteps == b.microsteps;
}

// COMMIT <count>: check the pending table and apply it. After the first COMMIT the table is
// fixed until reset: an identical table (a bridge reconnecting) is OK, a different one is
// refused, so pins and driver objects are never set up twice.
void Protocol::cmdCommit(const char* seq, int argc, char** argv) {
  if (!needState(seq, true, false, true)) {
    return;
  }
  int32_t count;
  if (argc != 1 || !parseInts(argv, 1, &count)) {
    err(seq, "BAD_ARGS", "COMMIT <driver count>");
    return;
  }
  char message[64];
  if (count != static_cast<int32_t>(pendingCount_)) {
    snprintf(message, sizeof(message), "count %ld, but %u DRIVER lines since HELLO",
             static_cast<long>(count), static_cast<unsigned>(pendingCount_));
    pendingCount_ = 0;
    err(seq, "BAD_ARGS", message);
    return;
  }
  if (!checkPending(message, sizeof(message))) {
    pendingCount_ = 0;
    err(seq, "BAD_ARGS", message);
    return;
  }
  if (driversConfigured) {
    bool same = pendingCount_ == driverCount;
    for (size_t i = 0; same && i < driverCount; ++i) {
      same = sameDriver(pending_[i], driverTable[i]);
    }
    pendingCount_ = 0;
    if (!same) {
      err(seq, "BAD_STATE", "driver table differs; reset the board");
      return;
    }
  } else {
    for (size_t i = 0; i < pendingCount_; ++i) {
      driverTable[i] = pending_[i];
    }
    driverCount = pendingCount_;
    pendingCount_ = 0;
    beginDrivers();
    driversConfigured = true;
  }
  snprintf(message, sizeof(message), "drivers=%u", static_cast<unsigned>(driverCount));
  ok(seq, message);
}

void Protocol::cmdLimits(const char* seq, int argc, char** argv) {
  if (!needConfigured(seq) || !needState(seq, true, false, true)) {
    return;
  }
  int joint = argc == 4 ? parseJoint(argv[0]) : -1;
  int32_t v[3];
  if (joint < 0 || !parseInts(argv + 1, 3, v)) {
    err(seq, "BAD_ARGS", "LIMITS <joint> <min> <max> <max_rate>");
    return;
  }
  if (v[0] > v[1] || v[2] <= 0 || static_cast<uint32_t>(v[2]) > kMaxRate) {
    char message[64];
    snprintf(message, sizeof(message), "need min <= max and 0 < max_rate <= %lu",
             static_cast<unsigned long>(kMaxRate));
    err(seq, "BAD_ARGS", message);
    return;
  }
  limits_[joint] = {v[0], v[1], static_cast<uint32_t>(v[2])};
  limitsSet_[joint] = true;
  if (hasLimits()) {
    motion.setLimits(limits_);
  }
  ok(seq);
}

void Protocol::cmdEnable(const char* seq, int argc, char** argv) {
  if (!needConfigured(seq) || !needState(seq, true, false, true)) {
    return;
  }
#if BENCH_TESTS
  if (argc > 0) {
    switchJoints(seq, argc, argv, true);
    return;
  }
#else
  (void)argc;
  (void)argv;
#endif
  setDriversEnabled(true);
  enabled_ = true;
  ok(seq);
}

void Protocol::cmdDisable(const char* seq, int argc, char** argv) {
  if (!needState(seq, true, false, true)) {
    return;
  }
#if BENCH_TESTS
  if (argc > 0) {
    switchJoints(seq, argc, argv, false);
    return;
  }
#else
  (void)argc;
  (void)argv;
#endif
  setDriversEnabled(false);
  enabled_ = false;
  forgetPositions();  // unpowered motors can be moved, and Z falls (D-31)
  ok(seq);
}

#if BENCH_TESTS
// Bench build: ENABLE <joint>... / DISABLE <joint>... switch only those joints (Z = both Z
// drivers), so a test can power just the motor under test. `enabled` stays 1 while any driver
// is on. Unlike a plain DISABLE this keeps `homed`: the joints that went limp lose their
// position, the others don't, and the PC (arm_bench) keeps track of which is which. SEG
// refuses to move a joint that is off. STATUS adds power=<6 x 0/1>.
void Protocol::switchJoints(const char* seq, int argc, char** argv, bool on) {
  uint32_t mask = 0;
  for (int i = 0; i < argc; ++i) {
    int j = parseJoint(argv[i]);
    if (j < 0) {
      err(seq, "BAD_ARGS", on ? "ENABLE [joint ...]" : "DISABLE [joint ...]");
      return;
    }
    mask |= 1U << j;
  }
  setJointsEnabled(mask, on);
  enabled_ = anyDriverEnabled();
  ok(seq);
}
#endif

// ----- homing (D-38, D-36) -----

// Every driver index of a joint, in table order. Returns how many.
size_t jointDrivers(int joint, size_t* out) {
  size_t n = 0;
  for (size_t d = 0; d < driverCount; ++d) {
    if (driverTable[d].joint == joint) {
      out[n++] = d;
    }
  }
  return n;
}

// The joint's driver type if every driver of it has that type and stall homing can use it:
// any number of TMC5160s (StallGuard2 over SPI), or one TMC2209 (StallGuard4 over UART, plus
// its DIAG pin on the joint's STOP_n). False otherwise.
bool homingDriverType(int joint, DriverType* type) {
  size_t drivers[kMaxDrivers];
  size_t count = jointDrivers(joint, drivers);
  *type = driverTable[drivers[0]].type;
  for (size_t i = 1; i < count; ++i) {
    if (driverTable[drivers[i]].type != *type) {
      return false;
    }
  }
  return *type == DriverType::TMC5160 || count == 1;
}

// HOMECFG <joint> <dir> <rate> <fast_rate> <accel> <search> <stop_pos> <backoff> <clearance>
//         <retouch>
// The moves of a joint's homing, in steps. Forgotten at HELLO, like LIMITS. Either method:
// HOMESG (stall) checks the drivers can stall-home; a gate works with any driver.
void Protocol::cmdHomecfg(const char* seq, int argc, char** argv) {
  if (!needConfigured(seq) || !needState(seq, true, false, true)) {
    return;
  }
  int joint = argc == 10 ? parseJoint(argv[0]) : -1;
  int32_t v[9];
  if (joint < 0 || !parseInts(argv + 1, 9, v)) {
    err(seq, "BAD_ARGS",
        "HOMECFG <joint> <dir> <rate> <fast_rate> <accel> <search> <stop_pos> <backoff> "
        "<clearance> <retouch>");
    return;
  }
  int32_t dir = v[0], rate = v[1], fastRate = v[2], accel = v[3], search = v[4];
  int32_t backoff = v[6], clearance = v[7], retouch = v[8];
  if ((dir != 1 && dir != -1) || rate <= 0 || rate > kMaxSpinRate || fastRate <= 0 ||
      fastRate > kMaxSpinRate || accel <= 0 || static_cast<uint32_t>(accel) > kMaxHomeAccel ||
      search <= 0 || backoff < 0 || clearance < 0 || retouch < 0) {
    char message[100];
    snprintf(message, sizeof(message),
             "dir +-1, rates 1..%ld, accel 1..%lu, search > 0, backoff/clearance/retouch >= 0",
             kMaxSpinRate, static_cast<unsigned long>(kMaxHomeAccel));
    err(seq, "BAD_ARGS", message);
    return;
  }
  HomeConfig& h = homeConfig_[joint];
  h.dir = static_cast<int8_t>(dir);
  h.rate = static_cast<uint32_t>(rate);
  h.fastRate = static_cast<uint32_t>(fastRate);
  h.accel = static_cast<uint32_t>(accel);
  h.search = search;
  h.stopPos = v[5];
  h.backoff = backoff;
  h.clearance = clearance;
  h.retouch = retouch;
  h.set = true;
  ok(seq);
}

// Checks a StallGuard setting and current for the joint's driver type. False with a reply.
bool Protocol::checkSg(const char* seq, int joint, int32_t sgt, int32_t current) {
  DriverType type;
  if (!homingDriverType(joint, &type)) {
    err(seq, "BAD_ARGS", "stall homing needs TMC5160 drivers or one TMC2209");
    return false;
  }
  char message[64];
  bool is5160 = type == DriverType::TMC5160;
  if (is5160 ? (sgt < -64 || sgt > 63) : (sgt < 0 || sgt > 255)) {
    err(seq, "BAD_ARGS", is5160 ? "sgt -64..63 (TMC5160 SGT)" : "sgt 0..255 (TMC2209 SGTHRS)");
    return false;
  }
  size_t drivers[kMaxDrivers];
  jointDrivers(joint, drivers);
  uint16_t run = driverTable[drivers[0]].run_current_ma;
  if (current < kMinCurrent || current > run) {
    snprintf(message, sizeof(message), "current %u..%u mA (up to the run current)",
             static_cast<unsigned>(kMinCurrent), static_cast<unsigned>(run));
    err(seq, "BAD_ARGS", message);
    return false;
  }
  return true;
}

// HOMESG <joint> <sgt> <current_ma> <drop_pct> <filter> <confirm> <learn> <touches>
//        <max_spread>
// The StallGuard side of a joint's homing. Forgotten at HELLO.
void Protocol::cmdHomesg(const char* seq, int argc, char** argv) {
  if (!needConfigured(seq) || !needState(seq, true, false, true)) {
    return;
  }
  int joint = argc == 9 ? parseJoint(argv[0]) : -1;
  int32_t v[8];
  if (joint < 0 || !parseInts(argv + 1, 8, v)) {
    err(seq, "BAD_ARGS",
        "HOMESG <joint> <sgt> <current_ma> <drop_pct> <filter> <confirm> <learn> <touches> "
        "<max_spread>");
    return;
  }
  if (!checkSg(seq, joint, v[0], v[1])) {
    return;
  }
  int32_t drop = v[2], filter = v[3], confirm = v[4], learn = v[5], touches = v[6];
  if (drop < 0 || drop > 90 || filter < 1 || filter > kMaxFilter || confirm < 1 ||
      confirm > 8 || learn < 1 || learn > kMaxLearn || touches < 0 || touches > kMaxTouches ||
      v[7] < 0) {
    char message[96];
    snprintf(message, sizeof(message),
             "drop_pct 0..90, filter 1..%u, confirm 1..8, learn 1..%u, touches 0..%u, "
             "max_spread >= 0", kMaxFilter, kMaxLearn, kMaxTouches);
    err(seq, "BAD_ARGS", message);
    return;
  }
  HomeConfig& h = homeConfig_[joint];
  h.sgt = static_cast<int16_t>(v[0]);
  h.current = static_cast<uint16_t>(v[1]);
  h.dropPct = static_cast<uint8_t>(drop);
  h.filter = static_cast<uint8_t>(filter);
  h.confirm = static_cast<uint8_t>(confirm);
  h.learn = static_cast<uint8_t>(learn);
  h.touches = static_cast<uint8_t>(touches);
  h.maxSpread = v[7];
  h.gate = false;
  h.sgSet = true;
  ok(seq);
}

// HOMEGATE <joint> <blocked 0|1> <touches> <max_spread>
// Home `joint` to the optical gate on its STOP_n pin instead of by StallGuard (D-40).
// blocked: the pin's level while the flag blocks the gate (arm.yaml gate_blocked_reads, the
// same for every gate). Forgotten at HELLO; a later HOMESG switches the joint back to stall.
void Protocol::cmdHomegate(const char* seq, int argc, char** argv) {
  if (!needConfigured(seq) || !needState(seq, true, false, true)) {
    return;
  }
  int joint = argc == 4 ? parseJoint(argv[0]) : -1;
  int32_t v[3];
  if (joint < 0 || !parseInts(argv + 1, 3, v)) {
    err(seq, "BAD_ARGS", "HOMEGATE <joint> <blocked 0|1> <touches> <max_spread>");
    return;
  }
  if ((v[0] != 0 && v[0] != 1) || v[1] < 0 || v[1] > kMaxTouches || v[2] < 0) {
    char message[64];
    snprintf(message, sizeof(message), "blocked 0 or 1, touches 0..%u, max_spread >= 0",
             kMaxTouches);
    err(seq, "BAD_ARGS", message);
    return;
  }
  HomeConfig& h = homeConfig_[joint];
  h.blocked = static_cast<uint8_t>(v[0]);
  h.touches = static_cast<uint8_t>(v[1]);
  h.maxSpread = v[2];
  h.gate = true;
  h.sgSet = true;
  ok(seq);
}

// Every driver of the joint is powered and answers. False with a reply.
bool Protocol::checkHomeDrivers(const char* seq, int joint) {
  size_t drivers[kMaxDrivers];
  size_t count = jointDrivers(joint, drivers);
  char message[64];
  for (size_t i = 0; i < count; ++i) {
    size_t d = drivers[i];
    if (!driverEnabled[d]) {
      snprintf(message, sizeof(message), "%s is off", driverTable[d].name);
      err(seq, "DISABLED", message);
      return false;
    }
    bool answered;
    if (driverTable[d].type == DriverType::TMC5160) {
      answered = spiDrivers[d]->version() == kVersion5160;
    } else {
      uartPorts[d]->listen();
      answered = uartDrivers[d]->version() == kVersion2209;
    }
    if (!answered) {
      snprintf(message, sizeof(message), "%s did not answer (motor power? run DRIVERS)",
               driverTable[d].name);
      err(seq, "NO_ANSWER", message);
      return false;
    }
  }
  return true;
}

// Sets up the homing of `joint` with home_ filled in: drivers, DIAG pin, state HOMING.
void Protocol::beginHome(int joint) {
  homeJoint_ = joint;
  sgDriverCount_ = jointDrivers(joint, sgDrivers_);
  homingDriverType(joint, &sgType_);
  touchDone_ = 0;
  hardCount_ = 0;
  failReason_ = nullptr;
  gateChecked_ = false;
  searched_ = 0;
  lastBase_ = lastNoise_ = -1;
  if (!home_.gate) {
    stallSettings(true);
  }
  motion.beginHoming();
}

// HOME <joint> [TRACE]: find one joint's hard stop by StallGuard. Replies at once, then
//   1. (clearance > 0) moves `clearance` away from the stop, in case it starts against it;
//   2. searches toward the stop at fast_rate, at most `search`, until a stall: position =
//      stop_pos (roughly);
//   3. `touches` times: backs off `retouch`, approaches at `rate` until a stall, and notes
//      where; the median of the touches is stop_pos;
//   4. backs off `backoff`.
// A stall: the averaged StallGuard reading `drop_pct` under the baseline learned at the start
// of that approach (D-38), or the backstop (TMC5160: its stall flag or a 0 reading;
// TMC2209: DIAG). Finishes with `! HOMED ...`, `! STOPPED` (STOP), or
// `! FAULT code=HOME_FAILED joint=.. reason=no_stall|spread|low_baseline|no_answer|diag_high`
// (gates: no_gate|gate_stuck|gate_wide|spread)
// (FAULT forgets every position). The other joints keep theirs: homed=1 once every joint is
// known (HOME or SETPOS). TRACE: a `! SG` event per reading and a `! TOUCH` per stall.
//
// With HOMEGATE (D-40) the joint homes to its optical gate instead, at the run current:
//   1. if the gate reads blocked, moves away (-dir) until it clears, at most `clearance`
//      (the flag's width), else reason=gate_stuck: the flag can't be that wide, so
//      gate_blocked_reads is wrong (or the gate is unplugged, or the flag jammed in it);
//   2. searches toward the gate (dir) at fast_rate, at most `search`, until it trips
//      (reason=no_gate if it doesn't): position = stop_pos (roughly);
//   3. after the first trip and its retreat: the polarity check. Moves on away from the gate
//      (-dir) by 2 x `clearance`, which must read clear the whole way (only the small tab
//      blocks the gate), else reason=gate_wide: what read "blocked" is far wider than a tab,
//      so gate_blocked_reads is wrong and the trip was the tab's far edge. Then comes back;
//   4. `touches` times: backs off past the trip by `retouch` (the gate must then read clear,
//      else gate_stuck), approaches at `rate` until it trips; the median trip is stop_pos;
//   5. moves to stop_pos - dir x backoff.
// Each trip notes the position in the interrupt and slows down, so the flag is passed a
// little. `! TOUCH ... how=gate` per trip with TRACE; no `! SG`.
void Protocol::cmdHome(const char* seq, int argc, char** argv) {
  if (!needConfigured(seq) || !needState(seq, true, false, false)) {
    return;
  }
  int joint = (argc == 1 || argc == 2) ? parseJoint(argv[0]) : -1;
  bool trace = argc == 2 && strcmp(argv[1], "TRACE") == 0;
  if (joint < 0 || (argc == 2 && !trace)) {
    err(seq, "BAD_ARGS", "HOME <joint> [TRACE]");
    return;
  }
  if (!hasLimits()) {
    err(seq, "NO_LIMITS", "send LIMITS for every joint first");
    return;
  }
  char message[64];
  if (!homeConfig_[joint].set || !homeConfig_[joint].sgSet) {
    snprintf(message, sizeof(message), "%s needs HOMECFG and HOMESG or HOMEGATE",
             kJointNames[joint]);
    err(seq, "BAD_STATE", message);
    return;
  }
  if (homeConfig_[joint].touches > 0 && homeConfig_[joint].retouch <= 0) {
    err(seq, "BAD_STATE", "touches need retouch > 0");
    return;
  }
  if (!checkHomeDrivers(seq, joint)) {
    return;
  }
  home_ = homeConfig_[joint];  // a copy: a HELLO meanwhile clears homeConfig_
  trace_ = trace;
  beginHome(joint);
  ok(seq);
  if (home_.gate) {
    startHomeStep(gateBlocked() ? HomeStep::kClear : HomeStep::kFast);
  } else {
    startHomeStep(home_.clearance > 0 ? HomeStep::kClear : HomeStep::kFast);
  }
}

#if BENCH_TESTS
// SGSCAN <joint> <steps> <rate> <accel> <current_ma> <sgt> <stop 0|1>   (bench build)
// For tuning (arm_bench's homing tab): one ramped move of `steps` (signed) at `rate` with the
// homing current and `sgt`, sending `! SG` events for every reading. stop 1: ends early on
// the backstop (TMC5160 stall flag or 0, TMC2209 DIAG), for finding a stop; the joint's
// position is then forgotten. Soft limits don't apply. Finishes with
// `! SCANNED joint=.. pos=.. moved=.. hard=0|1`.
void Protocol::cmdSgscan(const char* seq, int argc, char** argv) {
  if (!needConfigured(seq) || !needState(seq, true, false, false)) {
    return;
  }
  int joint = argc == 7 ? parseJoint(argv[0]) : -1;
  int32_t v[6];
  if (joint < 0 || !parseInts(argv + 1, 6, v)) {
    err(seq, "BAD_ARGS", "SGSCAN <joint> <steps> <rate> <accel> <current_ma> <sgt> <stop 0|1>");
    return;
  }
  if (v[0] == 0 || v[1] <= 0 || v[1] > kMaxSpinRate || v[2] <= 0 ||
      static_cast<uint32_t>(v[2]) > kMaxHomeAccel || (v[5] != 0 && v[5] != 1)) {
    err(seq, "BAD_ARGS", "steps != 0, rate 1..20000, accel 1..1000000, stop 0 or 1");
    return;
  }
  if (!checkSg(seq, joint, v[4], v[3]) || !checkHomeDrivers(seq, joint)) {
    return;
  }
  home_ = {};
  home_.dir = v[0] > 0 ? 1 : -1;
  home_.rate = home_.fastRate = static_cast<uint32_t>(v[1]);
  home_.accel = static_cast<uint32_t>(v[2]);
  home_.current = static_cast<uint16_t>(v[3]);
  home_.sgt = static_cast<int16_t>(v[4]);
  scanStop_ = v[5] == 1;
  trace_ = true;
  beginHome(joint);
  ok(seq);
  homeStep_ = HomeStep::kScan;
  startApproach(home_.dir, v[0] > 0 ? v[0] : -v[0], true, home_.rate);
}
#endif

// Homing current and StallGuard on for the joint being homed (on), or back to normal (off).
void Protocol::stallSettings(bool on) {
  for (size_t i = 0; i < sgDriverCount_; ++i) {
    size_t d = sgDrivers_[i];
    uint16_t current = on ? home_.current : driverTable[d].run_current_ma;
    if (driverTable[d].type == DriverType::TMC5160) {
      TMC5160Stepper& drv = *spiDrivers[d];
      drv.rms_current(current);
      drv.sfilt(false);  // a fresh reading every full step
      drv.sgt(on ? static_cast<int8_t>(home_.sgt) : 0);
      drv.TCOOLTHRS(on ? 0xFFFFF : 0);  // stall flag at every speed (TSTEP <= TCOOLTHRS)
    } else {
      uartPorts[d]->listen();
      TMC2209Stepper& drv = *uartDrivers[d];
      drv.rms_current(current);
      drv.SGTHRS(on ? static_cast<uint8_t>(home_.sgt) : 0);
      drv.TCOOLTHRS(on ? 0xFFFFF : 0);  // StallGuard4 and DIAG at every speed
    }
  }
}

// Starts one move of the sequence with StallGuard watching. toTarget: a fixed move (the scan);
// otherwise a search of at most `steps`.
void Protocol::startApproach(int8_t dir, int32_t steps, bool toTarget, uint32_t rate) {
  for (size_t i = 0; i < sgDriverCount_; ++i) {
    track_[i] = {};
  }
  atSpeedSeen_ = false;
  backstopTrip_ = false;
  lastSampleDone_ = INT32_MIN / 2;
  motion.startHomeMove(homeJoint_, dir, steps, toTarget, rate, home_.accel);
}

void Protocol::startHomeStep(HomeStep step) {
  if (motion.homeStopRequested()) {  // a STOP between two moves
    finishHoming(kHomeStopped);
    return;
  }
  homeStep_ = step;
  const HomeConfig& h = home_;
  if (h.gate) {
    int32_t pos = motion.position(homeJoint_);
    switch (step) {
      case HomeStep::kClear:
        startGateSearch(-h.dir, h.clearance, h.fastRate, false);
        break;
      case HomeStep::kFast:
        pass_ = 0;
        startGateSearch(h.dir, h.search, h.fastRate, true);
        break;
      case HomeStep::kRetreat: {
        int32_t past = (pos - lastTrip_) * h.dir;  // how far the slow-down passed the trip
        motion.startHomeMove(homeJoint_, -h.dir, (past > 0 ? past : 0) + h.retouch, true,
                             h.fastRate, h.accel);
        break;
      }
      case HomeStep::kTouch:
        pass_ = touchDone_ + 1;
        startGateSearch(h.dir, 2 * h.retouch, h.rate, true);
        break;
      case HomeStep::kCheck:
        // Away from the gate: must stay clear (a search that trips on "blocked").
        startGateSearch(-h.dir, 2 * h.clearance, h.fastRate, true);
        break;
      case HomeStep::kReturn:
        motion.startHomeMove(homeJoint_, h.dir, checkMoved_, true, h.fastRate, h.accel);
        break;
      case HomeStep::kBackoff: {
        // To exactly stop_pos - dir x backoff, whatever the last slow-down passed.
        int32_t delta = h.stopPos - h.dir * h.backoff - pos;
        if (delta != 0) {
          motion.startHomeMove(homeJoint_, delta > 0 ? 1 : -1, delta > 0 ? delta : -delta,
                               true, h.rate, h.accel);
        } else {
          finishHoming(kHomeArrived);
        }
        break;
      }
      default:
        break;
    }
    return;
  }
  switch (step) {
    case HomeStep::kClear:
      motion.startHomeMove(homeJoint_, -h.dir, h.clearance, true, h.fastRate, h.accel);
      break;
    case HomeStep::kFast:
      pass_ = 0;
      startApproach(h.dir, h.search, false, h.fastRate);
      break;
    case HomeStep::kRetreat:
      motion.startHomeMove(homeJoint_, -h.dir, h.retouch, true, h.fastRate, h.accel);
      break;
    case HomeStep::kTouch:
      pass_ = touchDone_ + 1;
      startApproach(h.dir, 2 * h.retouch, false, h.rate);
      break;
    case HomeStep::kBackoff:
      if (h.backoff > 0) {
        motion.startHomeMove(homeJoint_, -h.dir, h.backoff, true, h.rate, h.accel);
      } else {
        finishHoming(kHomeArrived);
      }
      break;
    default:
      break;
  }
}

// After the last touch: the median touch is the stop. False (and a fault) if they spread.
bool Protocol::settleTouches() {
  int32_t sorted[kMaxTouches];
  for (uint8_t i = 0; i < touchDone_; ++i) {
    int32_t v = touchPos_[i];
    uint8_t k = i;
    for (; k > 0 && sorted[k - 1] > v; --k) {
      sorted[k] = sorted[k - 1];
    }
    sorted[k] = v;
  }
  median_ = sorted[touchDone_ / 2];
  spread_ = sorted[touchDone_ - 1] - sorted[0];
  // The counter now reads the last touch; shift it so the median touch is stop_pos.
  int32_t now = motion.position(homeJoint_);
  motion.setJointPosition(homeJoint_, now + home_.stopPos - median_);
  if (home_.maxSpread > 0 && spread_ > home_.maxSpread) {
    failReason_ = "spread";
    return false;
  }
  return true;
}

void Protocol::markFound() {
  found_ |= 1U << homeJoint_;
  known_ |= 1U << homeJoint_;
}

// Main loop: follow the homing sequence (cmdHome) from move to move.
void Protocol::pollHoming() {
  if (motion.state() != State::kHoming || homeStep_ == HomeStep::kNone) {
    return;
  }
  uint8_t result = motion.homeResult();
  if (home_.gate && homeStep_ != HomeStep::kScan) {
    if (result != kHomeMoving) {
      pollGate(result);
    }
    return;
  }
  if (result == kHomeMoving) {
    if (homeStep_ == HomeStep::kFast || homeStep_ == HomeStep::kTouch ||
        homeStep_ == HomeStep::kScan) {
      watchStall();
    }
    return;
  }
  bool stalled = result == kHomeStalled;
  if (stalled && (motion.homeHard() || backstopTrip_)) {
    ++hardCount_;
  }
  switch (homeStep_) {
    case HomeStep::kClear:
    case HomeStep::kRetreat:
      if (result == kHomeArrived) {
        startHomeStep(homeStep_ == HomeStep::kClear ? HomeStep::kFast : HomeStep::kTouch);
      } else {
        finishHoming(result);
      }
      break;
    case HomeStep::kFast:
      searched_ = motion.homeDone();
      if (!stalled) {
        finishHoming(result);
      } else {
        traceTouch();
        motion.setJointPosition(homeJoint_, home_.stopPos);  // roughly; the touches refine it
        if (home_.touches == 0) {
          median_ = home_.stopPos;
          spread_ = 0;
          markFound();
          startHomeStep(HomeStep::kBackoff);
        } else {
          startHomeStep(HomeStep::kRetreat);
        }
      }
      break;
    case HomeStep::kTouch:
      if (!stalled) {
        finishHoming(result);
        break;
      }
      traceTouch();
      touchPos_[touchDone_++] = motion.position(homeJoint_);
      if (touchDone_ < home_.touches) {
        startHomeStep(HomeStep::kRetreat);
      } else if (settleTouches()) {
        markFound();
        startHomeStep(HomeStep::kBackoff);
      } else {
        finishHoming(kHomeNotFound);
      }
      break;
    case HomeStep::kBackoff:
      finishHoming(result);  // stopped while backing off: the position is still known
      break;
    case HomeStep::kScan:
      finishScan(stalled);
      break;
    case HomeStep::kNone:
    case HomeStep::kCheck:   // gates only
    case HomeStep::kReturn:
      break;
  }
}

void Protocol::traceTouch() {
  if (trace_ && home_.gate) {
    say("! TOUCH pass=%u pos=%ld how=gate\n", pass_, static_cast<long>(lastTrip_));
  } else if (trace_) {
    say("! TOUCH pass=%u pos=%ld how=%s\n", pass_,
        static_cast<long>(motion.position(homeJoint_)),
        motion.homeHard() || backstopTrip_ ? "hard" : "drop");
  }
}

// ----- gate homing (D-40) -----

FastPin Protocol::gatePin() const {
  return fastPin(kEndstopPins[jointEndstop(static_cast<Joint>(homeJoint_))]);
}

bool Protocol::gateBlocked() const {
  FastPin pin = gatePin();
  return ((pin.port->IDR & pin.bit) != 0) == (home_.blocked != 0);
}

// A search of at most `steps` in `dir` that ends (softly) when the gate reads blocked
// (blocked true) or clear (false).
void Protocol::startGateSearch(int8_t dir, int32_t steps, uint32_t rate, bool blocked) {
  motion.startHomeMove(homeJoint_, dir, steps, false, rate, home_.accel);
  bool level = blocked ? home_.blocked != 0 : home_.blocked == 0;
  motion.armDiag(gatePin(), level, true);
}

// Main loop: the gate sequence (cmdHome) from move to move, once a move has ended.
void Protocol::pollGate(uint8_t result) {
  bool tripped = result == kHomeStalled;
  if (result == kHomeStopped) {
    finishHoming(result);  // STOP (while backing off, the position is still known)
    return;
  }
  switch (homeStep_) {
    case HomeStep::kClear:
      if (tripped) {
        startHomeStep(HomeStep::kFast);
      } else {
        failReason_ = "gate_stuck";
        finishHoming(kHomeNotFound);
      }
      break;
    case HomeStep::kFast:
      searched_ = motion.homeDone();
      if (!tripped) {
        finishHoming(result);  // not found: no_gate
        break;
      }
      lastTrip_ = motion.homeTripPos();
      traceTouch();
      // The count read lastTrip_ at the trip: shift it so the trip is stop_pos (roughly).
      motion.setJointPosition(homeJoint_,
                              motion.position(homeJoint_) + home_.stopPos - lastTrip_);
      lastTrip_ = home_.stopPos;
      if (home_.touches == 0) {
        median_ = home_.stopPos;
        spread_ = 0;
      }
      startHomeStep(HomeStep::kRetreat);  // then the polarity check (kCheck)
      break;
    case HomeStep::kRetreat:
      if (gateBlocked()) {
        failReason_ = "gate_stuck";
        finishHoming(kHomeNotFound);
      } else {
        startHomeStep(gateChecked_ ? HomeStep::kTouch : HomeStep::kCheck);
      }
      break;
    case HomeStep::kCheck:
      if (tripped) {
        failReason_ = "gate_wide";  // "blocked" far wider than the tab: wrong polarity
        finishHoming(kHomeNotFound);
        break;
      }
      gateChecked_ = true;
      checkMoved_ = motion.homeDone();
      if (home_.touches == 0) {
        markFound();
        startHomeStep(HomeStep::kBackoff);
      } else {
        startHomeStep(HomeStep::kReturn);
      }
      break;
    case HomeStep::kReturn:
      startHomeStep(HomeStep::kTouch);
      break;
    case HomeStep::kTouch:
      if (!tripped) {
        finishHoming(result);
        break;
      }
      lastTrip_ = motion.homeTripPos();
      traceTouch();
      touchPos_[touchDone_++] = lastTrip_;
      if (touchDone_ < home_.touches) {
        startHomeStep(HomeStep::kRetreat);
      } else if (settleTouches()) {
        markFound();
        startHomeStep(HomeStep::kBackoff);
      } else {
        finishHoming(kHomeNotFound);
      }
      break;
    case HomeStep::kBackoff:
      finishHoming(result);
      break;
    default:
      break;
  }
}

// One StallGuard reading of driver d. False if the driver didn't answer. `hard`: the
// TMC5160's own stall flag, or a 0 reading.
bool Protocol::readSg(size_t d, int* sg, bool* hard) {
  *hard = false;
  if (driverTable[d].type == DriverType::TMC5160) {
    uint32_t status = spiDrivers[d]->DRV_STATUS();
    if (status == 0 || status == 0xFFFFFFFF) {  // nothing on the bus
      return false;
    }
    *sg = static_cast<int>(status & 0x3FF);       // SG_RESULT
    *hard = ((status >> 24) & 1) || *sg == 0;     // stallGuard flag
    return true;
  }
  uartPorts[d]->listen();
  TMC2209Stepper& drv = *uartDrivers[d];
  drv.CRCerror = false;
  *sg = drv.SG_RESULT();
  return !drv.CRCerror;
}

// Main loop, while an approach runs at speed: read StallGuard on every driver of the joint
// once per full step (both Z drivers: a stall on either stops Z), learn the baseline, then
// watch for the drop.
void Protocol::watchStall() {
  if (!motion.homeAtSpeed() || failReason_) {
    return;  // StallGuard reads low while speeding up
  }
  uint32_t nowMs = millis();
  if (!atSpeedSeen_) {
    atSpeedSeen_ = true;
    atSpeedMs_ = nowMs;
  }
  if (nowMs - atSpeedMs_ < kHomeSettleMs) {
    return;
  }
  bool scan = homeStep_ == HomeStep::kScan;
  bool backstop = !scan || scanStop_;
  if (sgType_ == DriverType::TMC2209 && backstop && home_.sgt > 0 && !motion.diagArmed()) {
    FastPin diag = fastPin(kEndstopPins[jointEndstop(static_cast<Joint>(homeJoint_))]);
    if (diag.port->IDR & diag.bit) {  // high before any stall: no DIAG jumper?
      failReason_ = "diag_high";
      motion.requestStop(kEventStopped);
      return;
    }
    motion.armDiag(diag);
  }
  int32_t done = motion.homeDone();
  uint16_t microsteps = driverTable[sgDrivers_[0]].microsteps;
  if (done - lastSampleDone_ < microsteps) {
    return;  // the drivers update StallGuard once per full step
  }
  if (sgType_ == DriverType::TMC2209 && nowMs - lastSampleMs_ < kUartSampleMs) {
    return;
  }
  lastSampleDone_ = done;
  lastSampleMs_ = nowMs;

  int readings[kMaxDrivers] = {};
  bool stall = false;
  for (size_t i = 0; i < sgDriverCount_; ++i) {
    bool hard;
    if (!readSg(sgDrivers_[i], &readings[i], &hard)) {
      failReason_ = "no_answer";
      motion.requestStop(kEventStopped);
      return;
    }
    if (hard && backstop) {
      stall = true;
      backstopTrip_ = true;
    }
    if (scan) {
      continue;
    }
    SgTrack& t = track_[i];
    float sg = static_cast<float>(readings[i]);
    if (t.n < home_.learn) {
      t.sum += sg;
      t.sumSq += sg * sg;
      if (++t.n == home_.learn) {
        t.base = t.sum / t.n;
        float var = t.sumSq / t.n - t.base * t.base;
        t.noise = var > 0 ? sqrtf(var) : 0;
        if (home_.dropPct && t.base < kMinBaseline) {
          failReason_ = "low_baseline";
        }
        lastBase_ = t.base;
        lastNoise_ = t.noise;
      }
      continue;
    }
    t.window[t.next] = static_cast<uint16_t>(readings[i]);
    t.next = (t.next + 1) % home_.filter;
    if (t.filled < home_.filter) {
      ++t.filled;
    }
    float sum = 0;
    for (uint8_t k = 0; k < t.filled; ++k) {
      sum += t.window[k];
    }
    float avg = sum / t.filled;
    float depth = t.base * home_.dropPct / 100.0f;
    if (depth < kNoiseSigmas * t.noise) {
      depth = kNoiseSigmas * t.noise;
    }
    t.thr = t.base - depth;
    if (home_.dropPct && t.filled == home_.filter && avg < t.thr) {
      if (++t.below >= home_.confirm) {
        stall = true;
      }
    } else {
      t.below = 0;
      if (avg > t.base - depth / 2) {  // not dropping: follow slow drift
        t.base += (avg - t.base) / kDriftDiv;
      }
    }
  }
  if (failReason_) {
    motion.requestStop(kEventStopped);
    return;
  }
  if (trace_) {
    char text[40];
    int n = snprintf(text, sizeof(text), "%d", readings[0]);
    for (size_t i = 1; i < sgDriverCount_ && n < static_cast<int>(sizeof(text)); ++i) {
      n += snprintf(text + n, sizeof(text) - n, ",%d", readings[i]);
    }
    const SgTrack& t = track_[0];
    bool learned = !scan && t.n >= home_.learn;
    say("! SG pass=%u pos=%ld sg=%s base=%d thr=%d\n", pass_,
        static_cast<long>(motion.position(homeJoint_)), text,
        learned ? static_cast<int>(t.base) : -1, learned ? static_cast<int>(t.thr) : -1);
  }
  if (stall) {
    motion.homeStall();
  }
}

void Protocol::finishHoming(uint8_t result) {
  if (!home_.gate) {
    stallSettings(false);
  }
  homeStep_ = HomeStep::kNone;
  const char* name = kJointNames[homeJoint_];
  const char* reason = failReason_;
  if (!reason && result == kHomeNotFound) {
    reason = home_.gate ? "no_gate" : "no_stall";
  }
  if (reason) {
    forgetPositions();
    motion.endHoming(State::kFault);
    say("! FAULT code=HOME_FAILED joint=%s reason=%s pass=%u searched=%ld spread=%ld base=%d "
        "noise=%d\n", name, reason, pass_, static_cast<long>(searched_),
        static_cast<long>(touchDone_ >= 2 ? spread_ : 0), static_cast<int>(lastBase_),
        static_cast<int>(lastNoise_));
  } else if (result == kHomeStopped) {
    motion.endHoming(State::kIdle);
    say("! STOPPED\n");
  } else {
    // Touch offsets from the median, steps.
    char touches[64] = "-";
    int n = 0;
    for (uint8_t i = 0; i < touchDone_ && n < static_cast<int>(sizeof(touches)); ++i) {
      n += snprintf(touches + n, sizeof(touches) - n, i ? ",%ld" : "%ld",
                    static_cast<long>(touchPos_[i] - median_));
    }
    motion.endHoming(State::kIdle);
    say("! HOMED joint=%s pos=%ld searched=%ld touches=%s spread=%ld hard=%u base=%d noise=%d\n",
        name, static_cast<long>(motion.position(homeJoint_)), static_cast<long>(searched_),
        touches, static_cast<long>(spread_), hardCount_, static_cast<int>(lastBase_),
        static_cast<int>(lastNoise_));
  }
}

void Protocol::finishScan(bool stalled) {
  stallSettings(false);
  homeStep_ = HomeStep::kNone;
  if (stalled) {  // pushed into something: steps may have slipped
    known_ &= ~(1U << homeJoint_);
    found_ &= ~(1U << homeJoint_);
  }
  if (failReason_) {
    known_ &= ~(1U << homeJoint_);
    found_ &= ~(1U << homeJoint_);
  }
  motion.endHoming(State::kIdle);
  if (motion.homeStopRequested() && !stalled && !failReason_) {
    say("! STOPPED\n");
    return;
  }
  say("! SCANNED joint=%s pos=%ld moved=%ld hard=%d%s%s\n", kJointNames[homeJoint_],
      static_cast<long>(motion.position(homeJoint_)), static_cast<long>(motion.homeDone()),
      stalled ? 1 : 0, failReason_ ? " reason=" : "", failReason_ ? failReason_ : "");
}

void Protocol::cmdSetpos(const char* seq, int argc, char** argv) {
  if (!needConfigured(seq) || !needState(seq, true, false, false)) {
    return;
  }
  int32_t steps[kJointCount];
  if (argc != kJointCount || !parseInts(argv, kJointCount, steps)) {
    char message[32];
    snprintf(message, sizeof(message), "SETPOS <%d positions>", kJointCount);
    err(seq, "BAD_ARGS", message);
    return;
  }
  // A joint homed by HOME stays "found" if SETPOS leaves it where it is (arm_bridge's
  // "Set home here" keeps the homed joints and declares the rest).
  for (int j = 0; j < kJointCount; ++j) {
    if (!(known_ & (1U << j)) || steps[j] != motion.position(j)) {
      found_ &= ~(1U << j);
    }
  }
  motion.setPosition(steps);
  known_ = kAllJoints;
  ok(seq);
}

void Protocol::cmdSeg(const char* seq, int argc, char** argv) {
  if (!needConfigured(seq) || !needState(seq, true, true, false) || !needReady(seq)) {
    return;
  }
  int32_t v[1 + kJointCount];
  if (argc != 1 + kJointCount || !parseInts(argv, 1 + kJointCount, v)) {
    char message[32];
    snprintf(message, sizeof(message), "SEG <dur_us> <%d targets>", kJointCount);
    err(seq, "BAD_ARGS", message);
    return;
  }
  if (v[0] < static_cast<int32_t>(kMinSegmentUs) || v[0] > static_cast<int32_t>(kMaxSegmentUs)) {
    err(seq, "BAD_ARGS", "dur_us must be 1000..1000000");
    return;
  }
  if (motion.freeSlots() == 0) {
    err(seq, "QUEUE_FULL");
    return;
  }
  uint32_t dur = static_cast<uint32_t>(v[0]);
  const int32_t* targets = v + 1;
  bool fresh = motion.state() == State::kIdle && motion.queueEmpty();
  char message[64];
  for (int j = 0; j < kJointCount; ++j) {
    int32_t from = fresh ? motion.position(j) : lastTarget_[j];
    const JointLimits& l = limits_[j];
    if (targets[j] < l.min || targets[j] > l.max) {
      snprintf(message, sizeof(message), "%s %ld not in [%ld, %ld]", kJointNames[j],
               static_cast<long>(targets[j]), static_cast<long>(l.min), static_cast<long>(l.max));
      err(seq, "OUT_OF_LIMITS", message);
      return;
    }
#if BENCH_TESTS
    if (targets[j] != from && !jointPowered(j)) {  // single-joint power (switchJoints)
      snprintf(message, sizeof(message), "%s is off", kJointNames[j]);
      err(seq, "DISABLED", message);
      return;
    }
#endif
    uint64_t steps = static_cast<uint64_t>(llabs(static_cast<int64_t>(targets[j]) - from));
    if (steps * 1000000ULL > static_cast<uint64_t>(l.max_rate) * dur) {
      snprintf(message, sizeof(message), "%s needs %lu steps/s, max %lu", kJointNames[j],
               static_cast<unsigned long>(steps * 1000000ULL / dur),
               static_cast<unsigned long>(l.max_rate));
      err(seq, "TOO_FAST", message);
      return;
    }
  }

  // Whole ticks only; carry the leftover microseconds into the next segment so a long
  // path doesn't drift.
  if (fresh) {
    usRemainder_ = 0;
  }
  uint32_t total = dur + usRemainder_;
  Segment s;
  s.ticks = total / kUsPerTick;
  usRemainder_ = total % kUsPerTick;
  s.seq = seq[0] == '-' ? 0 : static_cast<uint32_t>(strtoul(seq, nullptr, 10));
  for (int j = 0; j < kJointCount; ++j) {
    s.target[j] = targets[j];
  }
  motion.push(s);
  for (int j = 0; j < kJointCount; ++j) {
    lastTarget_[j] = targets[j];
  }
  ok(seq);
}

void Protocol::cmdGo(const char* seq, int, char**) {
  if (!needConfigured(seq) || !needState(seq, true, true, false) || !needReady(seq)) {
    return;
  }
  if (motion.state() == State::kIdle) {
    if (motion.queueEmpty()) {
      err(seq, "BAD_STATE", "queue is empty");
      return;
    }
    motion.setState(State::kRunning);
  }
  ok(seq);
}

void Protocol::cmdEnd(const char* seq, int, char**) {
  if (!needState(seq, true, true, false)) {
    return;
  }
  motion.markEnd();
  ok(seq);
}

void Protocol::cmdStop(const char* seq, int, char**) {
  // Never refused.
  State s = motion.state();
  motion.requestStop(kEventStopped);
  ok(seq);
  if (s == State::kIdle) {
    say("! STOPPED\n");  // already still
  }
}

void Protocol::cmdStatus(const char* seq, int, char**) {
  char extra[280];
  int n = snprintf(extra, sizeof(extra), "state=%s configured=%d homed=%d enabled=%d limits=%d pos=",
                   stateName(visibleState()), driversConfigured, homed(), enabled_,
                   hasLimits());
  for (int j = 0; j < kJointCount; ++j) {
    n += snprintf(extra + n, sizeof(extra) - n, j ? ",%ld" : "%ld",
                  static_cast<long>(motion.position(j)));
  }
  n += snprintf(extra + n, sizeof(extra) - n, " seg=%lu",
                static_cast<unsigned long>(motion.playingSeq()));
  for (int j = 0; j < kJointCount; ++j) {  // which joints HOME found (D-38)
    n += snprintf(extra + n, sizeof(extra) - n, j ? ",%d" : " found=%d",
                  (found_ >> j) & 1 ? 1 : 0);
  }
#if BENCH_TESTS
  for (int j = 0; j < kJointCount; ++j) {  // which joints are powered (switchJoints)
    n += snprintf(extra + n, sizeof(extra) - n, j ? ",%d" : " power=%d", jointPowered(j));
  }
  if (driversConfigured) {  // each joint's endstop pin, raw (as ENDSTOPS), even while moving
    for (int j = 0; j < kJointCount; ++j) {
      uint8_t stop = jointEndstop(static_cast<Joint>(j));
      n += snprintf(extra + n, sizeof(extra) - n, j ? ",%d" : " stops=%d",
                    digitalRead(kEndstopPins[stop]));
    }
  }
#endif
  (void)n;
  ok(seq, extra);
}

void Protocol::cmdClear(const char* seq, int, char**) {
  if (motion.state() == State::kFault) {
    motion.setState(State::kIdle);
  }
  ok(seq);
}

void Protocol::cmdPing(const char* seq, int, char**) { ok(seq); }

// =============================================================================================
// 7. Bring-up commands (only while IDLE)
// =============================================================================================

const char* const kHelp =
    "Protocol v3 commands (docs/control_system_decisions.md, section 4):\n"
    "  HELLO, LIMITS <joint> <min> <max> <max_rate>, ENABLE, DISABLE, HOME <joint>,\n"
    "  SETPOS <6 steps>, SEG <dur_us> <6 steps>, GO, END, STOP, STATUS, CLEAR, PING\n"
    "  HOME <joint> [TRACE]          stall (D-38) or gate (D-40) homing; TRACE: ! SG/TOUCH\n"
    "  HOMECFG <joint> <dir> <rate> <fast_rate> <accel> <search> <stop_pos> <backoff>\n"
    "          <clearance> <retouch>           homing moves, steps (from arm.yaml)\n"
    "  HOMESG <joint> <sgt> <current_ma> <drop_pct> <filter> <confirm> <learn> <touches>\n"
    "         <max_spread>                      homing stall detection\n"
    "  HOMEGATE <joint> <blocked 0|1> <touches> <max_spread>\n"
    "                                           home to the optical gate instead (D-40)\n"
    "Driver table (from arm_config; ros2 run arm_config arm_config_board_lines prints it):\n"
    "  DRIVER <name> <joint> <slot> <5160|2209> <invert 0|1> <current_ma> <microsteps>\n"
    "  COMMIT <count>               check and apply the DRIVER lines since HELLO. Fixed\n"
    "                               until reset; until then motion and bring-up commands\n"
    "                               answer NOT_CONFIGURED and every driver stays off.\n"
    "Bring-up commands (IDLE only):\n"
    "  INFO                         firmware version, CPU clock, and the longest step\n"
    "                               interrupt since boot (tick_max) vs its budget\n"
    "  DRIVERS                      configure all drivers and check they answer\n"
    "                               (needs motor power; run again after it's cycled)\n"
    "  SPIN <joint> <steps> [rate]  move one joint at a constant rate (default 400\n"
    "                               steps/s); ENABLE first. Any input aborts.\n"
    "  ENDSTOPS                     raw endstop input levels (by STOP_n until COMMIT)\n"
#if BENCH_TESTS
    "Bench test commands (bench build, IDLE only):\n"
    "  SGSCAN <joint> <steps> <rate> <accel> <current_ma> <sgt> <stop 0|1>\n"
    "                               a ramped move sending ! SG per StallGuard reading\n"
    "                               (homing tuning); stop 1 ends on a stall\n"
    "  STALLSEEK FOCUS <steps> <rate> <sgthrs> <current_ma>\n"
    "                               turn focus at a constant rate until StallGuard trips\n"
    "                               or <steps> are done; prints SG lines while moving.\n"
    "                               ENABLE and DRIVERS first. Any input aborts.\n"
    "  ENABLE <joint> [joint ...]   power only those joints (Z = both Z drivers)\n"
    "  DISABLE <joint> [joint ...]  switch only those joints off (they lose their\n"
    "                               position; the others keep theirs). STATUS power=\n"
    "                               shows which joints are on.\n"
#endif
    "Joints: THETA Z R YAW PITCH FOCUS. A leading number is the sequence number (optional).\n";

// Blocking, constant speed, no acceleration. Moves the motor outside the step generator,
// so the board forgets its position (homed=0).
BringUpResult spin(const char* seq, unsigned long q, int argc, char** argv) {
  int joint = argc >= 2 ? parseJoint(argv[0]) : -1;
  if (joint < 0) {
    say("%s ERR BAD_ARGS q=%lu SPIN <joint> <steps> [rate]\n", seq, q);
    return BringUpResult::kDone;
  }
  long steps = strtol(argv[1], nullptr, 10);
  long rate = argc >= 3 ? strtol(argv[2], nullptr, 10) : kDefaultSpinRate;
  if (rate <= 0 || rate > kMaxSpinRate) {
    say("%s ERR BAD_ARGS q=%lu rate must be 1..%ld steps/s\n", seq, q, kMaxSpinRate);
    return BringUpResult::kDone;
  }
  for (size_t d = 0; d < driverCount; ++d) {
    if (driverTable[d].joint == joint && !driverEnabled[d]) {
      say("%s ERR DISABLED q=%lu ENABLE first\n", seq, q);
      return BringUpResult::kDone;
    }
  }

  setDirection(joint, steps >= 0);
  delayMicroseconds(5);  // direction setup time before the first step
  long total = labs(steps);
  uint32_t interval = 1000000UL / rate;
  uint32_t next = micros();
  long done = 0;
  for (; done < total && !Serial.available(); ++done) {
    while (static_cast<int32_t>(micros() - next) < 0) {
    }
    next += interval;
    stepPulse(1U << joint);
  }
  if (done < total) {
    say("%s ERR ABORTED q=%lu after %ld of %ld steps\n", seq, q, done, total);
  } else {
    say("%s OK q=%lu %s moved %ld steps\n", seq, q, kJointNames[joint], steps);
  }
  return BringUpResult::kDoneMoved;
}

#if BENCH_TESTS
const uint32_t kStallIgnoreMs = 100;   // DIAG ignored this long after starting
const uint32_t kStallSampleMs = 25;    // StallGuard reading printed this often (a read ~8 ms)

// The focus stall test (arm_bench). Reduced current, StallGuard threshold `sgthrs` (stall when
// SG_RESULT <= 2 * sgthrs), constant rate, stops on the DIAG pin. While moving it prints
//   SG t=<ms> steps=<n> sg=<SG_RESULT>
// and finishes with
//   <seq> OK q=.. result=stall|limit|aborted steps=<signed steps> t_ms=<ms> sg_min=<n>
// sg_min is the lowest reading after the first kStallIgnoreMs (-1 if none). The board keeps
// counting the position (steps that slipped against a stop are counted too), so homed stays.
// Afterwards the threshold is cleared and the run current put back.
BringUpResult stallSeekCommand(const char* seq, unsigned long q, int argc, char** argv) {
  const char* usage = "STALLSEEK FOCUS <steps> <rate> <sgthrs> <current_ma>";
  int joint = argc == 5 ? parseJoint(argv[0]) : -1;
  if (joint != FOCUS) {
    // Only FOCUS's driver slot has its DIAG jumper fitted (D-36).
    say("%s ERR BAD_ARGS q=%lu %s (FOCUS only)\n", seq, q, usage);
    return BringUpResult::kDone;
  }
  int32_t v[4];
  if (!parseInts(argv + 1, 4, v)) {
    say("%s ERR BAD_ARGS q=%lu %s\n", seq, q, usage);
    return BringUpResult::kDone;
  }
  long steps = v[0], rate = v[1], sgthrs = v[2], current = v[3];
  size_t d = 0;
  while (d < driverCount && driverTable[d].joint != joint) {
    ++d;
  }
  if (d == driverCount || driverTable[d].type != DriverType::TMC2209) {
    say("%s ERR BAD_STATE q=%lu FOCUS's driver must be a TMC2209 (StallGuard4)\n", seq, q);
    return BringUpResult::kDone;
  }
  const DriverConfig& c = driverTable[d];
  if (steps == 0 || rate <= 0 || rate > kMaxSpinRate || sgthrs < 0 || sgthrs > 255 ||
      current < kMinStallCurrent || current > c.run_current_ma) {
    say("%s ERR BAD_ARGS q=%lu steps != 0, rate 1..%ld, sgthrs 0..255, current %ld..%u mA\n",
        seq, q, kMaxSpinRate, kMinStallCurrent, static_cast<unsigned>(c.run_current_ma));
    return BringUpResult::kDone;
  }
  if (!driverEnabled[d]) {
    say("%s ERR DISABLED q=%lu ENABLE first\n", seq, q);
    return BringUpResult::kDone;
  }
  TMC2209Stepper& drv = *uartDrivers[d];
  uartPorts[d]->listen();
  if (drv.version() != kVersion2209) {
    say("%s ERR NO_ANSWER q=%lu %s driver did not answer (motor power? run DRIVERS)\n", seq,
        q, c.name);
    return BringUpResult::kDone;
  }
  drv.rms_current(current);
  drv.SGTHRS(static_cast<uint8_t>(sgthrs));
  drv.TCOOLTHRS(0xFFFFF);  // StallGuard on at every speed (it is on while TSTEP <= TCOOLTHRS)

  setDirection(joint, steps >= 0);
  delayMicroseconds(5);  // direction setup time before the first step
  StallSeek& s = stallSeek;
  s.stalled = false;
  s.done = 0;
  s.total = labs(steps);
  s.rate = static_cast<uint64_t>(rate) * kOneStep / kTickHz;
  s.phase = 0;
  s.ticks = 0;
  s.ignoreTicks = kStallIgnoreMs * (kTickHz / 1000);
  s.stepMask = 1U << joint;
  s.diag = fastPin(kEndstopPins[jointEndstop(static_cast<Joint>(joint))]);
  barrier();
  s.active = true;

  uint32_t start = millis();
  uint32_t nextSample = start;
  int sgMin = -1;
  bool aborted = false;
  while (s.active) {
    if (Serial.available()) {  // any input aborts; the line is then run as usual
      s.active = false;
      aborted = true;
      break;
    }
    uint32_t now = millis();
    if (static_cast<int32_t>(now - nextSample) >= 0) {
      uint16_t sg = drv.SG_RESULT();
      uint32_t t = millis() - start;
      if (t >= kStallIgnoreMs && (sgMin < 0 || sg < sgMin)) {
        sgMin = sg;
      }
      say("SG t=%lu steps=%ld sg=%u\n", static_cast<unsigned long>(t),
          static_cast<long>(s.done), sg);
      nextSample = millis() + kStallSampleMs;
    }
  }
  uint32_t elapsed = millis() - start;
  int32_t moved = steps >= 0 ? s.done : -s.done;

  drv.SGTHRS(0);
  drv.TCOOLTHRS(0);
  drv.rms_current(c.run_current_ma);

  int32_t pos[kJointCount];
  for (int j = 0; j < kJointCount; ++j) {
    pos[j] = motion.position(j);
  }
  pos[joint] += moved;
  motion.setPosition(pos);

  const char* result = aborted ? "aborted" : s.stalled ? "stall" : "limit";
  say("%s OK q=%lu result=%s steps=%ld t_ms=%lu sg_min=%d\n", seq, q, result,
      static_cast<long>(moved), static_cast<unsigned long>(elapsed), sgMin);
  return BringUpResult::kDone;
}
#endif

BringUpResult bringUpCommand(const char* seq, const char* command, int argc, char** argv) {
  unsigned long q = motion.freeSlots();
  if (strcmp(command, "HELP") == 0) {
    Serial.print(kHelp);
    say("%s OK q=%lu\n", seq, q);
  } else if (strcmp(command, "INFO") == 0) {
    say("%s OK q=%lu firmware=%s build=%s sysclk=%lu tick_max=%lu tick_budget=%lu\n", seq, q,
        kFirmwareVersion, BENCH_TESTS ? "bench" : "run",
        static_cast<unsigned long>(HAL_RCC_GetSysClockFreq()),
        static_cast<unsigned long>(tickMaxCycles),
        static_cast<unsigned long>(SystemCoreClock / kTickHz));
  } else if (strcmp(command, "DRIVERS") == 0) {
    if (!needConfigured(seq)) {
      return BringUpResult::kDone;
    }
    if (configureDrivers()) {
      say("%s OK q=%lu all drivers answered\n", seq, q);
    } else {
      say("%s ERR NO_ANSWER q=%lu some drivers did not answer\n", seq, q);
    }
  } else if (strcmp(command, "ENDSTOPS") == 0) {
    say("%s OK q=%lu", seq, q);
    if (driversConfigured) {  // by joint (each joint's first driver's slot)
      for (uint8_t j = 0; j < kJointCount; ++j) {
        uint8_t stop = jointEndstop(static_cast<Joint>(j));
        say(" %s=%d", kJointNames[j], digitalRead(kEndstopPins[stop]));
      }
    } else {  // no table yet: by input
      for (uint8_t i = 0; i < 8; ++i) {
        say(" STOP_%u=%d", i, digitalRead(kEndstopPins[i]));
      }
    }
    say("\n");
  } else if (strcmp(command, "SPIN") == 0) {
    if (!needConfigured(seq)) {
      return BringUpResult::kDone;
    }
    return spin(seq, q, argc, argv);
#if BENCH_TESTS
  } else if (strcmp(command, "STALLSEEK") == 0) {
    if (!needConfigured(seq)) {
      return BringUpResult::kDone;
    }
    return stallSeekCommand(seq, q, argc, argv);
#endif
  } else {
    return BringUpResult::kUnknown;
  }
  return BringUpResult::kDone;
}

// =============================================================================================
// 8. setup / loop
// =============================================================================================

// Collects USB serial bytes into lines and hands each to the protocol.
void readSerial() {
  while (Serial.available()) {
    char c = static_cast<char>(Serial.read());
    if (c == '\n' || c == '\r') {
      if (lineTooLong) {
        say("- ERR BAD_ARGS q=%lu line too long\n", static_cast<unsigned long>(motion.freeSlots()));
      } else if (lineLength > 0) {
        line[lineLength] = '\0';
        protocol.handleLine(line, millis());
      }
      lineLength = 0;
      lineTooLong = false;
    } else if (lineLength < static_cast<size_t>(kMaxLine)) {
      line[lineLength++] = c;
    } else {
      lineTooLong = true;
    }
  }
}

void setup() {
  makeSafe();            // drivers disabled, heaters off, cooling fan on, before anything else
  Serial.begin(115200);  // USB serial: the baud rate is ignored
  beginCycleCounter();
  // No beginDrivers() here: the driver pins are set up by the first COMMIT.

  // Above USB (priority 1), so serial traffic never delays a step.
  stepTimer = new HardwareTimer(TIM6);
  stepTimer->setOverflow(kTickHz, HERTZ_FORMAT);
  stepTimer->setInterruptPriority(0, 0);
  stepTimer->attachInterrupt(onStepTimer);
  stepTimer->resume();
}

void loop() {
  readSerial();
  protocol.poll(millis());
}
