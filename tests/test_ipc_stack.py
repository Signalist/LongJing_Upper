import pathlib
import subprocess
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]


class IpcStackTest(unittest.TestCase):
    def test_only_sdk_ipc_allocations_are_enlarged(self):
        with tempfile.TemporaryDirectory() as directory:
            path = pathlib.Path(directory)
            (path / 'freertos').mkdir()
            (path / 'freertos/FreeRTOS.h').write_text('''#pragma once
#include <stdint.h>
using BaseType_t=int; using UBaseType_t=unsigned;
using TaskFunction_t=void(*)(void*); using TaskHandle_t=void*;
#define configMAX_PRIORITIES 25
#define pdPASS 1
''')
            (path / 'freertos/task.h').write_text('#include "FreeRTOS.h"\n')
            (path / 'check.cpp').write_text(r'''
#include <cassert>
#include <freertos/task.h>
#include <UpperIpcStack.h>
unsigned observed; int outcome=1;
void task(void*) {}
extern "C" int __real_xTaskCreatePinnedToCore(TaskFunction_t fn,const char*,
 uint32_t n,void* arg,unsigned,void** handle,int) {
 assert(fn==task && arg==(void*)123 && handle==nullptr);
 observed=n;return outcome;
}
extern "C" int __wrap_xTaskCreatePinnedToCore(TaskFunction_t,const char*,
 uint32_t,void*,unsigned,void**,int);
void check(const char* name,unsigned n,unsigned priority,int core,unsigned want) {
 assert(__wrap_xTaskCreatePinnedToCore(task,name,n,(void*)123,priority,nullptr,core)==outcome);
 assert(observed==want);
}
int main() {
 assert(upperIpcStackBytes(0)==0 && upperIpcStackBytes(2)==0);
 check("loopTask",1024,1,1,1024); check(nullptr,1024,24,0,1024);
 check("ipc0_other",1024,24,0,1024); check("ipc0",1024,24,1,1024);
 check("ipc0",1024,1,0,1024); check("ipc0",1024,24,-1,1024);
 check("ipc0",1024,24,0,2048); assert(upperIpcStackBytes(0)==2048);
 outcome=0; check("ipc1",1024,24,1,2048); assert(upperIpcStackBytes(1)==0);
 outcome=1; check("ipc1",4096,24,1,4096); assert(upperIpcStackBytes(1)==4096);
}
''')
            source = ROOT / 'libraries/UpperIpcStack/src'
            binary = path / 'check.exe'
            subprocess.run(['g++', '-std=c++17', '-I', str(path), '-I', str(source),
                            str(source / 'UpperIpcStack.cpp'), str(path / 'check.cpp'),
                            '-o', str(binary)], check=True, capture_output=True)
            subprocess.run([str(binary)], check=True, capture_output=True)
