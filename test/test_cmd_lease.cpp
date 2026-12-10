// Host test for the command lease. No hardware, no PlatformIO.
// g++ -std=c++17 -Wall -Wextra -Iinclude -o /tmp/test_cmd_lease test/test_cmd_lease.cpp && /tmp/test_cmd_lease

#include "rover_cmd_lease.h"

#include <stdio.h>

namespace {
int g_fails = 0;
void expect(bool cond, const char* msg) {
  if (!cond) {
    fprintf(stderr, "FAIL %s\n", msg);
    g_fails++;
  }
}
}  // namespace

int main() {
  {  // steady 20 Hz stream: moving from the second command, full window once warm
    RoverCmdLease l;
    uint32_t t = 10000;
    expect(l.on_arrival(t) == 0 && !l.valid(t), "first command after boot earns nothing");
    t += 50;
    expect(l.on_arrival(t) > 0 && l.valid(t), "second on-cadence command is live");
    for (int i = 0; i < 20; i++) {
      t += 50;
      l.on_arrival(t);
    }
    expect(l.valid(t + 399) && !l.valid(t + 400), "warm 20 Hz stream keeps the 400 ms window");
  }
  {  // sparse 5 Hz stream still holds the cap
    RoverCmdLease l;
    uint32_t t = 5000;
    l.on_arrival(t);
    for (int i = 0; i < 6; i++) {
      t += 200;
      l.on_arrival(t);
      expect(l.valid(t + 190), "5 Hz stays live between commands");
    }
  }
  {  // the 10:12:53 runaway: spin stream, link stalls, old spin commands arrive late
    RoverCmdLease l;
    uint32_t t = 20000;
    for (int i = 0; i < 20; i++) {  // healthy stream, the board is driving
      l.on_arrival(t);
      t += 50;
    }
    t += 1000;  // link stalls for one second: nothing arrives
    expect(!l.valid(t), "stalled link: lease has expired");
    // delayed spin commands are flushed in one burst (1 ms apart); the zero never arrives
    uint32_t burst_total = 0;
    for (int i = 0; i < 18; i++) {
      burst_total = l.on_arrival(t);
      t += 1;
    }
    expect(burst_total <= 40, "burst of stale commands earns only a few tens of ms");
    expect(!l.valid(t + 60), "stale burst cannot keep the drive moving");
  }
  {  // stale commands trickling in one at a time after a stall earn nothing
    RoverCmdLease l;
    uint32_t t = 30000;
    for (int i = 0; i < 20; i++) {
      l.on_arrival(t);
      t += 50;
    }
    t += 900;
    for (int i = 0; i < 6; i++) {
      expect(l.on_arrival(t) == 0 && !l.valid(t), "isolated late command earns nothing");
      t += 300;
    }
  }
  {  // recovery: once the stream is back at cadence the drive moves again
    RoverCmdLease l;
    uint32_t t = 40000;
    l.on_arrival(t);
    t += 2000;
    l.on_arrival(t);
    t += 50;
    l.on_arrival(t);
    expect(l.valid(t), "stream back at cadence is live after one command");
  }
  {  // millis() wrap
    RoverCmdLease l;
    uint32_t t = 0xFFFFFF00u;
    for (int i = 0; i < 10; i++) {
      l.on_arrival(t);
      t += 50;
    }
    expect(l.valid(t), "lease survives the 32-bit millis wrap");
  }
  {  // reset drops the lease
    RoverCmdLease l;
    uint32_t t = 1000;
    for (int i = 0; i < 10; i++) {
      l.on_arrival(t);
      t += 50;
    }
    l.reset();
    expect(!l.valid(t), "reset clears the lease");
  }
  if (g_fails == 0) printf("test_cmd_lease: all passed\n");
  return g_fails == 0 ? 0 : 1;
}
