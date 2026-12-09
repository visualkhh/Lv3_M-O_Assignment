// Codex R4 recheck 2 F (12-09): DynamixelSDKWrapper::write_before with the real wrapper + SDK and a fake port.
// FakePort/status() copied from ../wrapper/wrapper_fake_test.cpp.
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>
#include <mutex>
#include <chrono>
#include <thread>
#define private public
#include "p3_capture_hardware/dynamixel_sdk_wrapper.hpp"
#undef private
#include "p3_dxl_sdk/protocol2_packet_handler.h"
using namespace p3dxl;
using robotis::p3_capture_hardware::DynamixelSDKWrapper;
static uint16_t crc16(const uint8_t * d, size_t n)
{  // Dynamixel Protocol 2.0 CRC-16 (poly 0x8005, init 0, MSB first)
  uint16_t c = 0;
  for (size_t i = 0; i < n; i++) {
    c ^= (uint16_t)d[i] << 8;
    for (int b = 0; b < 8; b++) {c = (c & 0x8000) ? (uint16_t)((c << 1) ^ 0x8005) : (uint16_t)(c << 1);}
  }
  return c;
}
static std::vector<uint8_t> status(uint8_t id, std::vector<uint8_t> params, uint8_t err = 0)
{  // already stuffed params are passed as they go on the wire
  std::vector<uint8_t> p{0xFF, 0xFF, 0xFD, 0x00, id, 0, 0, 0x55, err};
  p.insert(p.end(), params.begin(), params.end());
  uint16_t len = (uint16_t)(params.size() + 4); p[5] = len & 0xFF; p[6] = len >> 8;
  uint16_t c = crc16(p.data(), p.size()); p.push_back(c & 0xFF); p.push_back(c >> 8);
  return p;
}


class FakePort : public PortHandler {
public:
 std::vector<uint8_t> bytes;size_t at=0;int writes=0;std::string mode;bool failtx=false;
 FakePort(){is_using_=false;}
 bool openPort()override{return true;} void closePort()override{} void clearPort()override{at=bytes.size();}
 void setPortName(const char*)override{} char* getPortName()override{return nullptr;}
 bool setBaudRate(int)override{return true;} int getBaudRate()override{return 1000000;}
 int getBytesAvailable()override{return bytes.size()-at;}
 int readPort(uint8_t*p,int n)override{int k=std::min(n,(int)(bytes.size()-at));if(k)memcpy(p,bytes.data()+at,k);at+=k;return k;}
 int writePort(uint8_t*p,int n)override{
  writes++;if(failtx)return 0;
  uint8_t ins=p[7];bytes.clear();at=0;
  if(ins==1)bytes=status(200,{0x90,1,1});
  if(ins==2){
   int len=p[10]+256*p[11];
   if(mode=="timeout"){}
   else if(mode=="late_write")bytes=status(200,{});
   else if(mode=="wrong_model")bytes=status(200,{0x91,1});
   else if(mode=="status_error")bytes=status(200,std::vector<uint8_t>(len),7);
   else if(mode=="old_same_len")bytes=status(200,std::vector<uint8_t>(len,77));
   else {std::vector<uint8_t>d(len);if(p[8]==0){d[0]=0x90;if(len>1)d[1]=1;}bytes=status(200,d);}
  }
  if(ins==3)bytes=status(200,{});
  return n;
 }
 void setPacketTimeout(uint16_t)override{}void setPacketTimeout(double)override{}bool isPacketTimeout()override{return true;}
};

using clk = std::chrono::steady_clock;
int main() {
  int fail = 0;
  auto check = [&](const char * n, bool ok) {printf("%s: %s\n", ok ? "PASS" : "FAIL", n); fail += !ok;};
  auto mk = [](DynamixelSDKWrapper & w) {auto * p = new FakePort; w.port_handler_ = p; w.packet_handler_ = Protocol2PacketHandler::getInstance(); return p;};
  uint8_t one = 1;
  {  // deadline ahead -> one packet, call <= deadline <= ..., ret >= call
    DynamixelSDKWrapper w(200); auto * p = mk(w); clk::time_point c, r; bool late = true;
    auto dl = clk::now() + std::chrono::milliseconds(100);
    bool ok = w.write_before(220, 1, &one, dl, c, r, late);
    check("deadline ahead: sent once, call <= deadline, reply after call", ok && !late && p->writes == 1 && c <= dl && r >= c && !w.is_locked());
  }
  {  // deadline passed -> nothing on the wire, bus NOT locked, later writes still work
    DynamixelSDKWrapper w(200); auto * p = mk(w); clk::time_point c, r; bool late = false;
    bool ok = w.write_before(220, 1, &one, clk::now() - std::chrono::milliseconds(1), c, r, late);
    check("deadline passed: not sent, not locked", !ok && late && p->writes == 0 && !w.is_locked() && w.write_byte(19, 1) && p->writes == 1);
  }
  {  // another thread holds the bus mutex 150 ms: the wait counts BEFORE the check -> late, nothing sent
    DynamixelSDKWrapper w(200); auto * p = mk(w); clk::time_point c, r; bool late = false;
    std::thread t([&] {std::lock_guard<std::mutex> g(w.sdk_handler_m_); std::this_thread::sleep_for(std::chrono::milliseconds(150));});
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    auto dl = clk::now() + std::chrono::milliseconds(60);
    bool ok = w.write_before(220, 1, &one, dl, c, r, late);
    t.join();
    check("mutex held 150 ms, deadline 60 ms ahead: late, nothing sent", !ok && late && p->writes == 0 && c > dl);
  }
  {  // no status reply -> comm failure, bus locked (as write()), not 'late'
    DynamixelSDKWrapper w(200); auto * p = mk(w); p->mode = "timeout"; clk::time_point c, r; bool late = true;
    p->bytes.clear();
    struct NoReply : FakePort {};
    p->failtx = true;
    bool ok = w.write_before(220, 1, &one, clk::now() + std::chrono::milliseconds(100), c, r, late);
    check("tx failure: refused, locked, not late", !ok && !late && w.is_locked());
    bool again = w.write_before(220, 1, &one, clk::now() + std::chrono::milliseconds(100), c, r, late);
    check("locked bus: second call refused before the clock check", !again && !late && p->writes == 1);
  }
  printf("%s\n", fail ? "SOME FAILED" : "ALL PASS");
  return fail != 0;
}
