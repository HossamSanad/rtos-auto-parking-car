// Self-test of the kernel model in shim/sim.cpp, with synthetic tasks.
//
// The firmware scenarios are only as trustworthy as this model, so its
// scheduling rules are checked here on their own: fixed priorities,
// preemption, round-robin among equals, priority inheritance, timeouts,
// queues and critical sections.
#include <string>
#include <vector>

#include "Arduino_FreeRTOS.h"
#include "check.h"
#include "queue.h"
#include "semphr.h"
#include "sim.h"

void setup() {}
void loop() {}

namespace {

std::vector<std::string> gLog;
void note(const char* what) { gLog.push_back(what); }

double msNow() { return sim::now() / 1000.0; }

// --- priority order ---------------------------------------------------------
void periodic(void* arg) {
  const char* name = static_cast<const char*>(arg);
  TickType_t last = xTaskGetTickCount();
  for (;;) {
    note(name);
    delayMicroseconds(300);
    vTaskDelayUntil(&last, 2);
  }
}

void priorityOrder() {
  sim::boot();
  // Created lowest first, so creation order cannot explain the result.
  xTaskCreate(periodic, "low", 0, const_cast<char*>("L"), 1, NULL);
  xTaskCreate(periodic, "mid", 0, const_cast<char*>("M"), 2, NULL);
  xTaskCreate(periodic, "high", 0, const_cast<char*>("H"), 3, NULL);
  sim::runFor(16 * 20 + 8);
  bool ordered = gLog.size() >= 30;
  for (size_t i = 0; i + 2 < gLog.size(); i += 3) {
    ordered = ordered && gLog[i] == "H" && gLog[i + 1] == "M" && gLog[i + 2] == "L";
  }
  EXPECT_MSG(ordered, "tasks made ready in the same tick run highest priority first, every time");
}

// --- preemption of a long low-priority job ------------------------------------
double gWorstLatencyMs = 0, gJobStartMs = -1, gJobEndMs = -1;
int gHighRuns = 0;

void highEveryTick(void*) {
  TickType_t last = xTaskGetTickCount();
  for (;;) {
    vTaskDelayUntil(&last, 1);
    const double sinceTick = msNow() - 16.0 * xTaskGetTickCount();
    if (sinceTick > gWorstLatencyMs) gWorstLatencyMs = sinceTick;
    ++gHighRuns;
    delayMicroseconds(500);
  }
}

void longLowJob(void*) {
  vTaskDelay(2);
  gJobStartMs = msNow();
  delayMicroseconds(40000);  // 40 ms of pure computation
  gJobEndMs = msNow();
  for (;;) vTaskDelay(1000);
}

void preemption() {
  sim::boot();
  xTaskCreate(longLowJob, "low", 0, NULL, 0, NULL);
  xTaskCreate(highEveryTick, "high", 0, NULL, 3, NULL);
  sim::runFor(200);
  EXPECT_MSG(gJobEndMs > 0, "the long low-priority job finishes");
  EXPECT_MSG(gJobEndMs - gJobStartMs > 40.9,
             "it takes longer than its 40 ms of work: it was interrupted");
  EXPECT_MSG(gHighRuns >= 11, "the high-priority task ran on every tick");
  EXPECT_MSG(gWorstLatencyMs < 0.1,
             "the high-priority task always starts within 0.1 ms of its tick");
  std::printf("       low job: %.1f ms of work took %.1f ms; worst high-task latency %.3f ms\n",
              40.0, gJobEndMs - gJobStartMs, gWorstLatencyMs);
}

// --- round-robin ----------------------------------------------------------------
int gSpinA = 0, gSpinB = 0;
void spinA(void*) { for (;;) { delayMicroseconds(1000); ++gSpinA; note("A"); } }
void spinB(void*) { for (;;) { delayMicroseconds(1000); ++gSpinB; note("B"); } }

void roundRobin() {
  sim::boot();
  xTaskCreate(spinA, "a", 0, NULL, 1, NULL);
  xTaskCreate(spinB, "b", 0, NULL, 1, NULL);
  sim::runFor(320);
  int switches = 0;
  for (size_t i = 1; i < gLog.size(); ++i) switches += gLog[i] != gLog[i - 1];
  EXPECT_MSG(gSpinA > 140 && gSpinB > 140,
             "two busy tasks of equal priority each get about half the CPU");
  EXPECT_MSG(switches >= 18 && switches <= 21,
             "they swap once per 16 ms tick (time slicing)");
  std::printf("       A ran %d ms, B ran %d ms, %d swaps in 320 ms\n", gSpinA,
              gSpinB, switches);
}

// --- priority inheritance -------------------------------------------------------
SemaphoreHandle_t gMutex;
double gHighAskedMs = -1, gHighGotMs = -1, gMidDoneMs = -1, gLowReleasedMs = -1;

void lowHolder(void*) {
  xSemaphoreTake(gMutex, portMAX_DELAY);
  delayMicroseconds(30000);  // long critical section
  gLowReleasedMs = msNow();
  xSemaphoreGive(gMutex);
  for (;;) vTaskDelay(1000);
}
void midHog(void*) {
  vTaskDelay(1);
  delayMicroseconds(60000);  // unrelated work that would starve "low"
  gMidDoneMs = msNow();
  for (;;) vTaskDelay(1000);
}
void highWaiter(void*) {
  vTaskDelay(1);
  gHighAskedMs = msNow();
  xSemaphoreTake(gMutex, portMAX_DELAY);
  gHighGotMs = msNow();
  xSemaphoreGive(gMutex);
  for (;;) vTaskDelay(1000);
}

void inheritance() {
  sim::boot();
  gMutex = xSemaphoreCreateMutex();
  xTaskCreate(lowHolder, "low", 0, NULL, 1, NULL);
  xTaskCreate(midHog, "mid", 0, NULL, 2, NULL);
  xTaskCreate(highWaiter, "high", 0, NULL, 3, NULL);
  sim::runFor(300);
  EXPECT_MSG(sim::stats().priorityInherits == 1,
             "the low-priority owner was boosted when the high task asked for the mutex");
  EXPECT_MSG(gHighGotMs - gHighAskedMs < 16.0,
             "the high task waits only for the rest of the critical section (under 16 ms)");
  EXPECT_MSG(gMidDoneMs > gHighGotMs,
             "the middle task did not get in between (no priority inversion)");
  std::printf("       high asked at %.1f ms, got the mutex at %.1f ms; middle task finished at %.1f ms\n",
              gHighAskedMs, gHighGotMs, gMidDoneMs);
}

// --- mutex timeout ----------------------------------------------------------------
BaseType_t gTakeResult = -1;
double gTakeWaitedMs = 0;
void holdLong(void*) {
  xSemaphoreTake(gMutex, portMAX_DELAY);
  vTaskDelay(10);  // sleeps while holding it
  xSemaphoreGive(gMutex);
  for (;;) vTaskDelay(1000);
}
void takeWithTimeout(void*) {
  vTaskDelay(1);
  const double t0 = msNow();
  gTakeResult = xSemaphoreTake(gMutex, 2);
  gTakeWaitedMs = msNow() - t0;
  for (;;) vTaskDelay(1000);
}

void mutexTimeout() {
  sim::boot();
  gMutex = xSemaphoreCreateMutex();
  xTaskCreate(holdLong, "holder", 0, NULL, 1, NULL);
  xTaskCreate(takeWithTimeout, "taker", 0, NULL, 2, NULL);
  sim::runFor(300);
  EXPECT_MSG(gTakeResult == pdFALSE, "a take with a timeout gives up");
  EXPECT_MSG(gTakeWaitedMs > 16.0 && gTakeWaitedMs <= 32.1,
             "after its two ticks, not earlier and not later");
  EXPECT(sim::stats().mutexTimeouts == 1);
}

// --- queue wakes a higher-priority receiver at once --------------------------------
QueueHandle_t gQueue;
void receiver(void*) {
  for (;;) {
    int value;
    if (xQueueReceive(gQueue, &value, portMAX_DELAY) == pdTRUE) note("received");
  }
}
void sender(void*) {
  vTaskDelay(1);
  const int value = 7;
  note("sending");
  xQueueSend(gQueue, &value, 0);
  note("sender continues");
  for (;;) vTaskDelay(1000);
}

void queueHandoff() {
  sim::boot();
  gQueue = xQueueCreate(2, sizeof(int));
  xTaskCreate(sender, "sender", 0, NULL, 1, NULL);
  xTaskCreate(receiver, "receiver", 0, NULL, 2, NULL);
  sim::runFor(100);
  EXPECT_MSG(gLog.size() == 3 && gLog[0] == "sending" && gLog[1] == "received" &&
                 gLog[2] == "sender continues",
             "a send to a queue switches to the higher-priority receiver before the sender goes on");
}

// --- critical section holds back an interrupt ---------------------------------------
double gIsrAtMs = -1, gCriticalEndMs = -1;
void onEdge() { gIsrAtMs = msNow(); }
void criticalTask(void*) {
  vTaskDelay(1);
  taskENTER_CRITICAL();
  delayMicroseconds(3000);  // the edge arrives during this
  gCriticalEndMs = msNow();
  taskEXIT_CRITICAL();
  for (;;) vTaskDelay(1000);
}

void criticalSection() {
  sim::boot();
  pinMode(2, INPUT);
  attachInterrupt(digitalPinToInterrupt(2), onEdge, CHANGE);
  xTaskCreate(criticalTask, "task", 0, NULL, 1, NULL);
  sim::at(17000, [] { sim::setInput(2, 1); });
  sim::runFor(100);
  EXPECT_MSG(gIsrAtMs >= gCriticalEndMs && gIsrAtMs - gCriticalEndMs < 0.1,
             "an interrupt raised inside a critical section runs right after it ends");
}

const check::Scenario SCENARIOS[] = {
    {"priority-order", "ready in the same tick: highest priority runs first", priorityOrder},
    {"preemption", "a long low-priority job is preempted on every tick", preemption},
    {"round-robin", "equal priorities share the CPU by time slicing", roundRobin},
    {"inheritance", "a mutex prevents priority inversion", inheritance},
    {"mutex-timeout", "bounded wait on a mutex", mutexTimeout},
    {"queue-handoff", "a queue send wakes a higher-priority receiver at once", queueHandoff},
    {"critical-section", "interrupts wait for the end of a critical section", criticalSection},
};

}  // namespace

int main(int argc, char** argv) {
  return check::run(SCENARIOS, sizeof SCENARIOS / sizeof SCENARIOS[0], argc, argv);
}
