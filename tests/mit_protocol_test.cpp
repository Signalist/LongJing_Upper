#include "../DamiaoProtocol.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>

int main(int argc, char** argv) {
  assert(UpperMit::encodeCurrent(.1005f)==1005);
  assert(UpperMit::encodeCurrent(-.1005f)==uint16_t(int16_t(-1005)));
  assert(UpperMit::encodeCurrent(NAN)==0x8000);
  assert(UpperMit::encodeCurrent(10)==32767);
  assert(UpperMit::encodeCurrent(-10)==uint16_t(int16_t(-32767)));
  if (argc == 2) {
    uint8_t data[8];
    for (unsigned i = 0; i < 8; ++i) { char byte[3] = {argv[1][2*i], argv[1][2*i+1], 0}; data[i] = strtoul(byte, nullptr, 16); }
    auto c = UpperMit::unpack(data);
    printf("%.8f %.8f %.8f %.8f %.8f\n", c.p, c.v, c.kp, c.kd, c.torque);
    UpperMit::feedback(data, 4, true, c.p, c.v, c.torque);
    for (auto b : data) printf("%02x", b);
    puts("");
    return 0;
  }
  uint8_t neutral[] = {0x7f,0xff,0x7f,0xf0,0,0,7,0xff};
  auto c = UpperMit::unpack(neutral);
  assert(fabsf(c.p) < 0.001f && fabsf(c.v) < 0.008f && fabsf(c.torque) < 0.003f);
  assert(c.kp == 0 && c.kd == 0);
  assert(c.p == 0 && c.v == 0 && c.torque == 0);
  uint8_t low[8] = {}, high[8];
  for (auto& b : high) b = 0xff;
  auto l = UpperMit::unpack(low), h = UpperMit::unpack(high);
  assert(l.p == -12.5f && l.v == -30 && l.torque == -10);
  assert(h.p == 12.5f && h.v == 30 && h.kp == 500 && h.kd == 5 && h.torque == 10);
  assert(UpperMit::special(high) == 0xff);
  high[7] = 0xfc; assert(UpperMit::special(high) == 0xfc);
  high[2] = 1; assert(UpperMit::special(high) == -1);
  uint8_t feedback[8];
  UpperMit::feedback(feedback, 5, false, 100, -100, NAN);
  assert(feedback[0] == 5 && feedback[1] == 0xff && feedback[2] == 0xff);
  assert(feedback[3] == 0 && (feedback[4] >> 4) == 0);
  c = {1, 0, 8, 2, 0.01f};
  assert(UpperMit::current(c, 0, 0, 0.2f, 0.5f) == 0.5f);
  assert(UpperMit::current(c, 2, 0, 0.2f, 0.5f) == -0.5f);
  c = {0.01f, 0, 1, 0, 0};
  assert(UpperMit::current(c, 6.273185307f, 0, 1, 0.5f) == -0.5f);
  c = {7.0f, 0, 0.01f, 0, 0};
  assert(fabsf(UpperMit::current(c, 0, 0, 1, 1) - 0.07f) < 0.0001f);
  c = {0, 0, 0, 1, 0};
  assert(UpperMit::current(c, 0, 1, 0.2f, 0.5f) == -0.5f);
  assert(UpperMit::current(c, 0, 1, 0, 0.5f) == 0);
  puts("MIT codec and current-limit tests passed");
}
