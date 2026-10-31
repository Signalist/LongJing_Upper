import pathlib
import subprocess
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]


class MitVelocityTest(unittest.TestCase):
    def test_phase_delay_reset_and_clock_wrap(self):
        source = r'''
#include "MitVelocityFilter.h"
#include <cassert>
#include <cmath>
int main() {
  MitVelocityFilter filter;
  double xy=0,xx=0,yy=0, oldxy=0,oldyy=0;
  float old=0;
  for(unsigned i=0;i<4000;i++) {
    float raw=std::sin(2*3.141592653589793*8*i*.001);
    float out=filter.update(raw,i*1000);
    old+=(.001f/(.020f+.001f))*(raw-old);
    if(i>1000) {xy+=raw*out;xx+=raw*raw;yy+=out*out;oldxy+=raw*old;oldyy+=old*old;}
  }
  // At the observed oscillation frequency, the derivative path must have much
  // less phase lag than the ordinary 20 ms velocity feedback.
  assert(xy/std::sqrt(xx*yy)>.99);
  assert(oldxy/std::sqrt(xx*oldyy)<.8);
  filter.reset();assert(filter.update(-2,10)==-2);
  assert(filter.update(2,10)==-2); // no double advancement at one timestamp
  assert(filter.update(2,200010)==2); // discard history after a long pause
  filter.reset();assert(filter.update(0,UINT32_MAX-499)==0);
  float wrapped=filter.update(3,500);assert(std::fabs(wrapped-1)<1e-5);
  assert(std::isnan(filter.update(NAN,1500)));
  assert(filter.update(4,2500)==4);
}
'''
        with tempfile.TemporaryDirectory() as directory:
            path = pathlib.Path(directory)
            (path / 'test.cpp').write_text(source)
            binary = path / 'test.exe'
            subprocess.run(['g++', '-std=c++17', '-I', str(ROOT),
                            str(path / 'test.cpp'), '-o', str(binary)],
                           check=True, capture_output=True)
            subprocess.run([str(binary)], check=True, capture_output=True)
