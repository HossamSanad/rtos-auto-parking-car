// Host simulator: kernel model and hardware model. See sim.h.
#include "sim.h"

#include <algorithm>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <map>
#include <mutex>
#include <queue>
#include <thread>

#include "Adafruit_GFX.h"
#include "Arduino.h"
#include "Arduino_FreeRTOS.h"
#include "Servo.h"
#include "TouchScreen.h"
#include "queue.h"
#include "semphr.h"

struct SimTask {
  std::string name;
  int base = 0;          // priority given at creation
  int prio = 0;          // effective priority (raised by inheritance)
  bool ready = true;
  bool timed = false;    // blocked with a timeout
  TickType_t wake = 0;
  bool timedOut = false;
  int mutexesHeld = 0;
  uint64_t seq = 0;      // order within a priority level (lower runs first)
  SimMutex* waitMutex = nullptr;
  SimQueue* waitQueue = nullptr;
  std::condition_variable cv;
  bool run = false;
  TaskFunction_t fn = nullptr;
  void* arg = nullptr;
};

struct SimMutex {
  SimTask* owner = nullptr;
  std::vector<SimTask*> waiters;
};

struct SimQueue {
  size_t length = 0, itemSize = 0;
  std::deque<std::vector<uint8_t>> items;
  std::vector<SimTask*> receivers;
};

namespace {

using sim::Micros;

// Cost model, in microseconds of CPU time per call. Rough figures for a
// 16 MHz AVR; they only need to be the right order of magnitude.
const Micros COST_PIN = 4;
const Micros COST_ANALOG_READ = 112;
const Micros COST_ANALOG_WRITE = 8;
const Micros COST_KERNEL = 25;
const Micros COST_SERIAL_CHAR = 12;
const Micros COST_ISR_ENTRY = 8;
const Micros COST_TOUCH_READ = 600;
// An Uno fills a 320 x 240 parallel TFT in roughly a quarter of a second.
const double COST_FILL_PER_PIXEL = 3.5;
// Text with a background colour is drawn as 6 x 8 small filled rectangles
// per character, each with its own addressing overhead.
const Micros COST_GLYPH_CELL = 30;
const Micros TICK_US = 16000;
const size_t UART_TX_BUFFER = 64;

std::mutex gM;
thread_local std::unique_lock<std::mutex>* tlLock = nullptr;
std::unique_lock<std::mutex> gWorldLock(gM, std::defer_lock);

std::vector<SimTask*> gTasks;
std::vector<SimMutex*> gMutexes;
SimTask* gCurrent = nullptr;  // task holding the CPU; nullptr = idle / world
std::condition_variable gWorldCv;
bool gWorldRun = true;

Micros gNow = 0, gNextTick = 0, gStop = 0;
bool gStarted = false;
TickType_t gTick = 0;
uint64_t gSeq = 0;
int gCritical = 0, gInIsr = 0;

struct Event {
  Micros t;
  uint64_t seq;
  std::function<void()> fn;
  bool operator>(const Event& o) const {
    return t != o.t ? t > o.t : seq > o.seq;
  }
};
std::priority_queue<Event, std::vector<Event>, std::greater<Event>> gEvents;
uint64_t gEventSeq = 0;

std::vector<sim::TraceEvent> gTrace;
sim::Stats gStats = {0, 0, 0, 0};

void record(sim::TraceEvent::Kind kind, SimTask* t) {
  gTrace.push_back(sim::TraceEvent{kind, gNow, t->name, t->prio});
}

// Highest priority first; within a priority, the one that has waited longest.
SimTask* pickReady() {
  SimTask* best = nullptr;
  for (SimTask* t : gTasks) {
    if (!t->ready) continue;
    if (!best || t->prio > best->prio ||
        (t->prio == best->prio && t->seq < best->seq)) {
      best = t;
    }
  }
  return best;
}

void makeReady(SimTask* t) {
  t->ready = true;
  t->seq = ++gSeq;
  record(sim::TraceEvent::Wake, t);
}

// Hands the CPU to `next` (nullptr = the world thread) and sleeps until
// this thread is given the CPU again.
void switchTo(SimTask* next) {
  SimTask* self = gCurrent;
  if (next == self) return;
  if (next) record(sim::TraceEvent::Run, next);
  gCurrent = next;
  if (next) {
    next->run = true;
    next->cv.notify_one();
  } else {
    gWorldRun = true;
    gWorldCv.notify_one();
  }
  if (self) {
    self->run = false;
    self->cv.wait(*tlLock, [&] { return self->run; });
  } else {
    gWorldRun = false;
    gWorldCv.wait(*tlLock, [&] { return gWorldRun; });
  }
}

// Preempts the running task if a better candidate is ready.
void reschedule() {
  if (!gCurrent || gCritical > 0 || gInIsr > 0) return;
  SimTask* best = pickReady();
  if (best != gCurrent) switchTo(best);
}

void removeFrom(std::vector<SimTask*>& list, SimTask* t) {
  list.erase(std::remove(list.begin(), list.end(), t), list.end());
}

void refreshInheritance(SimMutex* m) {
  if (!m->owner) return;
  int prio = m->owner->base;
  // Simplification shared with FreeRTOS: only waiters of mutexes are
  // considered, and the base priority returns when no mutex is held.
  for (SimMutex* other : gMutexes) {
    if (other->owner != m->owner) continue;
    for (SimTask* w : other->waiters) prio = std::max(prio, w->prio);
  }
  m->owner->prio = prio;
}

void tick() {
  gNextTick += TICK_US;
  ++gTick;
  for (SimTask* t : gTasks) {
    if (t->ready || !t->timed) continue;
    if (static_cast<int16_t>(gTick - t->wake) < 0) continue;
    t->timedOut = true;
    if (t->waitMutex) {
      removeFrom(t->waitMutex->waiters, t);
      refreshInheritance(t->waitMutex);
      t->waitMutex = nullptr;
      ++gStats.mutexTimeouts;
    }
    if (t->waitQueue) {
      removeFrom(t->waitQueue->receivers, t);
      t->waitQueue = nullptr;
    }
    makeReady(t);
  }
  // Time slicing: the running task goes to the back of its priority level.
  if (gCurrent) {
    for (SimTask* t : gTasks) {
      if (t != gCurrent && t->ready && t->prio == gCurrent->prio) {
        gCurrent->seq = ++gSeq;
        break;
      }
    }
  }
}

// Runs every world event and tick that is due at the current time.
void processDue() {
  for (;;) {
    const bool eventDue = !gEvents.empty() && gEvents.top().t <= gNow;
    const bool tickDue = gStarted && gNextTick <= gNow;
    if (eventDue && (!tickDue || gEvents.top().t <= gNextTick)) {
      std::function<void()> fn = gEvents.top().fn;
      gEvents.pop();
      fn();
    } else if (tickDue) {
      tick();
    } else {
      return;
    }
  }
}

Micros nextDue() {
  Micros next = UINT64_MAX;
  if (!gEvents.empty()) next = gEvents.top().t;
  if (gStarted) next = std::min(next, gNextTick);
  return next;
}

bool blockCurrent(bool timed, TickType_t wake) {
  SimTask* self = gCurrent;
  if (!self) {
    std::fprintf(stderr, "sim: blocking call outside a task\n");
    std::_Exit(2);
  }
  self->ready = false;
  self->timed = timed;
  self->wake = wake;
  self->timedOut = false;
  record(sim::TraceEvent::Block, self);
  switchTo(pickReady());
  return !self->timedOut;
}

}  // namespace

// ---------------------------------------------------------------------------
// sim:: API
// ---------------------------------------------------------------------------
namespace sim {

void consume(Micros us) {
  if (gInIsr > 0 || gCritical > 0) {
    gNow += us;  // interrupts are off: nothing else can happen meanwhile
    return;
  }
  Micros remaining = us;
  for (;;) {
    processDue();
    if (gCurrent) {
      reschedule();
      if (gNow >= gStop) {  // the scenario wants control back
        switchTo(nullptr);
        continue;
      }
    }
    if (remaining == 0) break;
    Micros next = nextDue();
    if (gCurrent) next = std::min(next, gStop);
    const Micros step = next > gNow ? std::min(remaining, next - gNow) : 0;
    gNow += step;
    remaining -= step;
  }
}

Micros now() { return gNow; }

void at(Micros when, std::function<void()> fn) {
  gEvents.push(Event{when, ++gEventSeq, std::move(fn)});
}

void every(Micros period, std::function<void()> fn) {
  at(gNow + period, [period, fn] {
    fn();
    every(period, fn);
  });
}

void boot() {
  gWorldLock.lock();
  tlLock = &gWorldLock;
  setup();
  gStarted = true;
  gNextTick = gNow + TICK_US;
}

void runFor(double ms) {
  gStop = gNow + static_cast<Micros>(ms * 1000.0);
  while (gNow < gStop) {
    if (SimTask* best = pickReady()) {
      switchTo(best);
      continue;
    }
    // Idle: jump to whatever happens next.
    const Micros next = std::min(nextDue(), gStop);
    if (next > gNow) gNow = next;
    processDue();
  }
}

const std::vector<TraceEvent>& trace() { return gTrace; }
const Stats& stats() { return gStats; }

}  // namespace sim

// ---------------------------------------------------------------------------
// FreeRTOS API
// ---------------------------------------------------------------------------

BaseType_t xTaskCreate(TaskFunction_t fn, const char* name, uint16_t,
                       void* arg, UBaseType_t priority, TaskHandle_t* handle) {
  sim::consume(COST_KERNEL);
  SimTask* t = new SimTask;
  t->name = name;
  t->base = t->prio = static_cast<int>(priority);
  t->fn = fn;
  t->arg = arg;
  t->seq = ++gSeq;
  gTasks.push_back(t);
  std::thread([t] {
    std::unique_lock<std::mutex> lock(gM);
    tlLock = &lock;
    t->cv.wait(lock, [&] { return t->run; });
    t->fn(t->arg);
    std::fprintf(stderr, "sim: task %s returned\n", t->name.c_str());
    std::_Exit(2);
  }).detach();
  if (handle) *handle = t;
  if (gStarted) reschedule();
  return pdPASS;
}

void vTaskDelay(TickType_t ticks) {
  sim::consume(COST_KERNEL);
  if (ticks == 0) return;
  blockCurrent(true, static_cast<TickType_t>(gTick + ticks));
}

void vTaskDelayUntil(TickType_t* previousWake, TickType_t increment) {
  sim::consume(COST_KERNEL);
  const TickType_t wake = static_cast<TickType_t>(*previousWake + increment);
  *previousWake = wake;
  if (static_cast<int16_t>(wake - gTick) > 0) {
    blockCurrent(true, wake);
  }
}

TickType_t xTaskGetTickCount() {
  sim::consume(COST_PIN);
  return gTick;
}

void vPortEnterCritical() { ++gCritical; }

void vPortExitCritical() {
  if (--gCritical == 0) sim::consume(0);  // let pending interrupts in
}

QueueHandle_t xQueueCreate(UBaseType_t length, UBaseType_t itemSize) {
  sim::consume(COST_KERNEL);
  SimQueue* q = new SimQueue;
  q->length = length;
  q->itemSize = itemSize;
  return q;
}

static void deliver(SimQueue* q) {
  if (q->receivers.empty()) return;
  SimTask* best = q->receivers.front();
  for (SimTask* t : q->receivers) {
    if (t->prio > best->prio) best = t;
  }
  removeFrom(q->receivers, best);
  best->waitQueue = nullptr;
  makeReady(best);
}

BaseType_t xQueueSend(QueueHandle_t q, const void* item, TickType_t wait) {
  sim::consume(COST_KERNEL);
  if (q->items.size() >= q->length) {
    if (wait != 0) {
      std::fprintf(stderr, "sim: blocking xQueueSend is not modelled\n");
      std::_Exit(2);
    }
    return pdFALSE;
  }
  const uint8_t* bytes = static_cast<const uint8_t*>(item);
  q->items.emplace_back(bytes, bytes + q->itemSize);
  deliver(q);
  reschedule();
  return pdTRUE;
}

BaseType_t xQueueOverwrite(QueueHandle_t q, const void* item) {
  sim::consume(COST_KERNEL);
  q->items.clear();
  const uint8_t* bytes = static_cast<const uint8_t*>(item);
  q->items.emplace_back(bytes, bytes + q->itemSize);
  deliver(q);
  reschedule();
  return pdTRUE;
}

BaseType_t xQueueReceive(QueueHandle_t q, void* item, TickType_t wait) {
  sim::consume(COST_KERNEL);
  for (;;) {
    if (!q->items.empty()) {
      std::copy(q->items.front().begin(), q->items.front().end(),
                static_cast<uint8_t*>(item));
      q->items.pop_front();
      return pdTRUE;
    }
    if (wait == 0) return pdFALSE;
    q->receivers.push_back(gCurrent);
    gCurrent->waitQueue = q;
    if (!blockCurrent(wait != portMAX_DELAY,
                      static_cast<TickType_t>(gTick + wait))) {
      return pdFALSE;
    }
  }
}

SemaphoreHandle_t xSemaphoreCreateMutex() {
  sim::consume(COST_KERNEL);
  SimMutex* m = new SimMutex;
  gMutexes.push_back(m);
  return m;
}

BaseType_t xSemaphoreTake(SemaphoreHandle_t m, TickType_t wait) {
  sim::consume(COST_KERNEL);
  SimTask* self = gCurrent;
  if (!m->owner) {
    m->owner = self;
    if (self) ++self->mutexesHeld;
    return pdTRUE;
  }
  if (wait == 0) return pdFALSE;
  // Priority inheritance: the owner runs at the waiter's priority.
  if (m->owner->prio < self->prio) {
    m->owner->prio = self->prio;
    ++gStats.priorityInherits;
  }
  m->waiters.push_back(self);
  self->waitMutex = m;
  // On success xSemaphoreGive() has already made this task the owner.
  return blockCurrent(wait != portMAX_DELAY,
                      static_cast<TickType_t>(gTick + wait))
             ? pdTRUE
             : pdFALSE;
}

BaseType_t xSemaphoreGive(SemaphoreHandle_t m) {
  sim::consume(COST_KERNEL);
  SimTask* self = gCurrent;
  if (m->owner != self) {
    std::fprintf(stderr, "sim: mutex given by a task that does not own it\n");
    std::_Exit(2);
  }
  m->owner = nullptr;
  if (self && --self->mutexesHeld == 0) self->prio = self->base;
  if (!m->waiters.empty()) {
    SimTask* best = m->waiters.front();
    for (SimTask* t : m->waiters) {
      if (t->prio > best->prio) best = t;
    }
    removeFrom(m->waiters, best);
    best->waitMutex = nullptr;
    m->owner = best;
    ++best->mutexesHeld;
    refreshInheritance(m);
    makeReady(best);
  }
  reschedule();
  return pdTRUE;
}

// ---------------------------------------------------------------------------
// Arduino hardware model
// ---------------------------------------------------------------------------
namespace {

struct Pin {
  int mode = INPUT;
  int out = 0;
  int ext = 0;
  int pwm = -1;
  int analog = 0;
  void (*isr)() = nullptr;
};
const int PIN_COUNT = 80;
Pin gPins[PIN_COUNT];
std::vector<std::function<void(int)>> gPinHooks;

void pinChanged(int pin) {
  for (auto& hook : gPinHooks) hook(pin);
}

std::string gSerialOut;
std::deque<char> gSerialIn;
double gCharUs = 1e6 * 10 / 9600;
Micros gTxIdleAt = 0;

std::vector<sim::ServoWrite> gServoWrites;

std::map<std::pair<int, int>, std::string> gTexts;
std::map<std::pair<int, int>, int> gFills;
bool gTftBusy = false;
TSPoint gTouchPoint = {0, 0, 0};
int gAdcInProgress = 0;

}  // namespace

namespace sim {

int outputLevel(int pin) { return gPins[pin].out; }
bool isOutput(int pin) { return gPins[pin].mode == OUTPUT; }
int pwmDuty(int pin) {
  const Pin& p = gPins[pin];
  if (p.mode != OUTPUT) return 0;
  return p.pwm >= 0 ? p.pwm : (p.out ? 255 : 0);
}

void setInput(int pin, int level) {
  Pin& p = gPins[pin];
  if (p.ext == level) return;
  p.ext = level;
  if (p.isr) {
    ++gInIsr;
    gNow += COST_ISR_ENTRY;
    p.isr();
    --gInIsr;
  }
}

void setAnalog(int pin, int raw) { gPins[pin].analog = raw; }
void onPinChange(std::function<void(int)> hook) { gPinHooks.push_back(hook); }

void serialInject(const std::string& text) {
  gSerialIn.insert(gSerialIn.end(), text.begin(), text.end());
}
const std::string& serialOutput() { return gSerialOut; }
std::vector<std::string> serialLines() {
  std::vector<std::string> lines;
  std::string line;
  for (char c : gSerialOut) {
    if (c == '\n') {
      lines.push_back(line);
      line.clear();
    } else if (c != '\r') {
      line += c;
    }
  }
  return lines;
}

const std::vector<ServoWrite>& servoWrites() { return gServoWrites; }
int servoAngle() { return gServoWrites.empty() ? -1 : gServoWrites.back().angle; }

std::string textAt(int x, int y) {
  auto it = gTexts.find({x, y});
  return it == gTexts.end() ? std::string() : it->second;
}
int fillAt(int x, int y) {
  auto it = gFills.find({x, y});
  return it == gFills.end() ? -1 : it->second;
}
void touch(int rawX, int rawY, int pressure) {
  gTouchPoint = TSPoint{static_cast<int16_t>(rawX), static_cast<int16_t>(rawY),
                        static_cast<int16_t>(pressure)};
}
void release() { gTouchPoint = TSPoint{0, 0, 0}; }
bool tftBusy() { return gTftBusy; }
void setTftBusy(bool busy) { gTftBusy = busy; }

}  // namespace sim

void pinMode(uint8_t pin, uint8_t mode) {
  sim::consume(COST_PIN);
  gPins[pin].mode = mode == OUTPUT ? OUTPUT : INPUT;
  if (mode == INPUT_PULLUP) gPins[pin].ext = 1;
  pinChanged(pin);
}

void digitalWrite(uint8_t pin, uint8_t level) {
  sim::consume(COST_PIN);
  gPins[pin].out = level ? 1 : 0;
  gPins[pin].pwm = -1;
  pinChanged(pin);
}

int digitalRead(uint8_t pin) {
  sim::consume(COST_PIN);
  return gPins[pin].mode == OUTPUT ? gPins[pin].out : gPins[pin].ext;
}

int analogRead(uint8_t pin) {
  // Like the real one, this is not reentrant: a second call that starts
  // while a conversion is running disturbs it. Count such collisions.
  if (gAdcInProgress > 0) ++gStats.adcCollisions;
  ++gAdcInProgress;
  sim::consume(COST_ANALOG_READ);
  --gAdcInProgress;
  return gPins[pin].analog;
}

void analogWrite(uint8_t pin, int duty) {
  sim::consume(COST_ANALOG_WRITE);
  gPins[pin].pwm = duty;
  gPins[pin].out = duty > 0;
  pinChanged(pin);
}

unsigned long micros() {
  sim::consume(2);
  return static_cast<unsigned long>(gNow & 0xFFFFFFFFu);
}
unsigned long millis() {
  sim::consume(2);
  return static_cast<unsigned long>((gNow / 1000) & 0xFFFFFFFFu);
}
void delay(unsigned long ms) { sim::consume(static_cast<Micros>(ms) * 1000); }
void delayMicroseconds(unsigned int us) { sim::consume(us); }
void noInterrupts() { ++gCritical; }
void interrupts() { vPortExitCritical(); }

void attachInterrupt(uint8_t pin, void (*handler)(), int) {
  sim::consume(COST_PIN);
  gPins[pin].isr = handler;
}

size_t Print::print(const char* text) {
  size_t n = 0;
  for (; *text; ++text) n += write(static_cast<uint8_t>(*text));
  return n;
}
size_t Print::print(const __FlashStringHelper* text) {
  return print(reinterpret_cast<const char*>(text));
}
size_t Print::print(char c) { return write(static_cast<uint8_t>(c)); }
size_t Print::print(long value) {
  char buf[24];
  std::snprintf(buf, sizeof buf, "%ld", value);
  return print(buf);
}
size_t Print::print(unsigned long value) {
  char buf[24];
  std::snprintf(buf, sizeof buf, "%lu", value);
  return print(buf);
}
size_t Print::print(int value) { return print(static_cast<long>(value)); }
size_t Print::print(unsigned int value) {
  return print(static_cast<unsigned long>(value));
}
size_t Print::print(unsigned char value) {
  return print(static_cast<unsigned long>(value));
}
size_t Print::println() { return print("\r\n"); }

HardwareSerial Serial;

void HardwareSerial::begin(unsigned long baud) {
  gCharUs = 1e6 * 10 / static_cast<double>(baud);
}
int HardwareSerial::available() {
  sim::consume(COST_PIN);
  return static_cast<int>(gSerialIn.size());
}
int HardwareSerial::read() {
  sim::consume(COST_PIN);
  if (gSerialIn.empty()) return -1;
  const char c = gSerialIn.front();
  gSerialIn.pop_front();
  return static_cast<unsigned char>(c);
}
void HardwareSerial::flush() {
  while (gTxIdleAt > gNow) sim::consume(std::min<Micros>(200, gTxIdleAt - gNow));
}
size_t HardwareSerial::write(uint8_t c) {
  sim::consume(COST_SERIAL_CHAR);
  // The UART sends one character per gCharUs. When the 64-byte transmit
  // buffer is full, write() busy-waits, as the Arduino core does.
  const Micros full = static_cast<Micros>(UART_TX_BUFFER * gCharUs);
  while (gTxIdleAt > gNow && gTxIdleAt - gNow > full) sim::consume(100);
  gTxIdleAt = std::max(gTxIdleAt, gNow) + static_cast<Micros>(gCharUs);
  gSerialOut.push_back(static_cast<char>(c));
  return 1;
}

uint8_t Servo::attach(int) {
  sim::consume(COST_PIN);
  return 0;
}
void Servo::write(int angle) {
  sim::consume(COST_PIN);
  gServoWrites.push_back(sim::ServoWrite{gNow, angle});
}

void Adafruit_GFX::setRotation(uint8_t) { sim::consume(50); }
void Adafruit_GFX::fillScreen(uint16_t color) { fillRect(0, 0, 320, 240, color); }
void Adafruit_GFX::fillRect(int16_t x, int16_t y, int16_t w, int16_t h,
                            uint16_t color) {
  gTftBusy = true;
  sim::consume(50 + static_cast<Micros>(w * h * COST_FILL_PER_PIXEL));
  gFills[{x, y}] = color;
  gTftBusy = false;
}
void Adafruit_GFX::drawRect(int16_t, int16_t, int16_t w, int16_t h, uint16_t) {
  gTftBusy = true;
  sim::consume(100 + static_cast<Micros>(2 * (w + h) * COST_FILL_PER_PIXEL));
  gTftBusy = false;
}
void Adafruit_GFX::setTextSize(uint8_t size) { textSize_ = size; }
void Adafruit_GFX::setTextColor(uint16_t) {}
void Adafruit_GFX::setTextColor(uint16_t, uint16_t) {}
void Adafruit_GFX::setCursor(int16_t x, int16_t y) {
  cursorX_ = originX_ = x;
  cursorY_ = originY_ = y;
  gTexts[{x, y}].clear();
}
size_t Adafruit_GFX::write(uint8_t c) {
  gTftBusy = true;
  sim::consume(static_cast<Micros>(
      6 * 8 * (COST_GLYPH_CELL + textSize_ * textSize_ * COST_FILL_PER_PIXEL)));
  gTexts[{originX_, originY_}].push_back(static_cast<char>(c));
  cursorX_ = static_cast<int16_t>(cursorX_ + 6 * textSize_);
  gTftBusy = false;
  return 1;
}

TSPoint TouchScreen::getPoint() {
  // A touch read drives pins the display bus also uses. If a draw is in
  // progress (its task was preempted mid-way), the picture is corrupted.
  if (gTftBusy) ++gStats.busCollisions;
  sim::consume(COST_TOUCH_READ);
  return gTouchPoint;
}
