// PC test: block_server.cpp against the protocol spec v1 example packets (section 9)
#include <cstdio>
#include <cstring>
#include <vector>
#include "block_server.h"
#include "package_store.h"
static std::vector<uint8_t> pkg; static bool ready=true, nfa=true;
bool packageIsReady(){return ready;}
void packageCopy(uint32_t o,uint8_t d[],size_t n){memcpy(d,&pkg[o],n);}
bool newFirmwareFlag(){return nfa;}
void clearNewFirmwareFlag(){nfa=false;}
uint8_t packageSequence(){return 0;}
static int fails=0;
static void expect(const char* name, std::vector<uint8_t> req, std::vector<uint8_t> want, int dataOfs=-1, size_t dataLen=0){
  uint8_t rsp[RESPONSE_MAX_BYTES]; RequestInfo info;
  size_t n=handleRequest(req.data(),req.size(),nullptr,0,rsp,info);
  std::vector<uint8_t> got(rsp,rsp+n);
  if(dataOfs>=0){ // want = header bytes + status byte; file data in between
    std::vector<uint8_t> w(want.begin(),want.end()-1);
    w.insert(w.end(),pkg.begin()+dataOfs,pkg.begin()+dataOfs+dataLen); w.push_back(want.back()); want=w;}
  bool ok=(got==want);
  printf("%s  %s (%zu bytes)%s%s\n",ok?"PASS":"FAIL",name,n,info.shouldReply?"":" ignored: ",info.shouldReply?"":info.ignoreReason);
  if(!ok){fails++; printf("   got:"); for(auto b:got)printf(" %02X",b); printf("\n");}
}
int main(int c,char**v){
  FILE*f=fopen(v[1],"rb"); pkg.resize(205056); fread(pkg.data(),1,205056,f); fclose(f);
  expect("#1/#2 APP_REQ -> APP_RSP, new package ready", {0x11,0x01,0x00,0xAA,0xBB}, {0x11,0x81,0x03});
  expect("#3/#4 slot B manifest 128 @1602, flag stays", {0x11,0x03,0x42,0x06,0x01}, {0x11,0x83,0x03}, 102528,128);
  expect("     slot A manifest 64 @1 (2nd half), flag stays", {0x11,0x02,0x01,0x00,0x01}, {0x11,0x82,0x03}, 64,64);
  expect("#5/#6 first fw block 64 @1604, flag cleared", {0x11,0x02,0x44,0x06,0x01}, {0x11,0x82,0x02}, 102656,64);
  expect("#7/#8 128 @ odd 1605 -> ODD_INDEX", {0x11,0x03,0x45,0x06,0x01}, {0x11,0x84,0x03,0x02});
  expect("#9/#10 64 @3204 -> OUT_OF_FILE", {0x11,0x02,0x84,0x0C,0x01}, {0x11,0x84,0x02,0x02});
  expect("     64 @3203 (last block) served", {0x11,0x02,0x83,0x0C,0x01}, {0x11,0x82,0x02}, 3203*64,64);
  expect("     128 @3202 (last unit) served", {0x11,0x03,0x82,0x0C,0x01}, {0x11,0x83,0x02}, 3202*64,128);
  expect("     128 @3204 -> OUT_OF_FILE", {0x11,0x03,0x84,0x0C,0x01}, {0x11,0x84,0x02,0x02});
  expect("     64 @1601 (last slot A block) served", {0x11,0x02,0x41,0x06,0x01}, {0x11,0x82,0x02}, 1601*64,64);
  expect("     128 @0 block address 0 served", {0x11,0x03,0x00,0x00,0x01}, {0x11,0x83,0x02}, 0,128);
  expect("     128 @2 block address 2 served", {0x11,0x03,0x02,0x00,0x01}, {0x11,0x83,0x02}, 128,128);
  expect("#12 APP_REQ failed status + 3 bytes", {0x11,0x01,0x02,0x01,0x02,0x03}, {0x11,0x81,0x02});
  expect("     0-byte app payload accepted", {0x11,0x01}, {0x11,0x81,0x02});
  expect("     FOTA req with 0-byte app payload", {0x11,0x02,0x02,0x00}, {0x11,0x82,0x02}, 128,64);
  expect("     16-byte app payload accepted (20 B request)", {0x11,0x02,0x02,0x00,1,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0}, {0x11,0x82,0x02},128,64);
  expect("     17-byte app payload ignored", {0x11,0x01,1,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0}, {});
  expect("     wrong version byte ignored", {0x21,0x01,0x00}, {});
  expect("     unknown type ignored", {0x11,0x10,0x00}, {});
  expect("     1-byte packet ignored", {0x11}, {});
  expect("     FOTA req without index ignored", {0x11,0x02,0x02}, {});
  ready=false; nfa=false;
  expect("     package being replaced -> NO_PACKAGE", {0x11,0x03,0x02,0x00,0x01}, {0x11,0x84,0x01,0x00});
  expect("     APP_RSP while no package: status 0", {0x11,0x01,0x01}, {0x11,0x81,0x00});
  ready=true; nfa=true;
  // response with 15 free B bytes = 146 bytes max
  uint8_t app[15]; memset(app,0xEE,15); uint8_t rsp[RESPONSE_MAX_BYTES]; RequestInfo info;
  uint8_t req[]={0x11,0x03,0x00,0x00,0x01};
  size_t n=handleRequest(req,5,app,15,rsp,info);
  printf("%s  full-size FOTA_RSP_128 is 146 bytes (%zu)\n", n==146?"PASS":"FAIL", n); if(n!=146)fails++;
  // monitor
  FotaMonitor m; fotaMonitorReset(m);
  uint8_t r2[]={0x11,0x03,0x44,0x06,0x01}; handleRequest(r2,5,nullptr,0,rsp,info); fotaMonitorUpdate(m,info);
  bool okm = m.state==FOTA_VIEW_ACTIVE && m.progressPercent==0 && m.lastSlot=='B';
  uint8_t r3[]={0x11,0x03,0x42,0x0C,0x01}; handleRequest(r3,5,nullptr,0,rsp,info); fotaMonitorUpdate(m,info); // block 3138
  okm = okm && m.progressPercent==96;
  uint8_t r4[]={0x11,0x01,0x00}; handleRequest(r4,3,nullptr,0,rsp,info); fotaMonitorUpdate(m,info);
  okm = okm && m.state==FOTA_VIEW_SUCCESS;
  printf("%s  monitor: active -> progress 96%% -> success when bits clear (%s, %u%%)\n", okm?"PASS":"FAIL", fotaViewStateText(m.state), m.progressPercent); if(!okm)fails++;
  printf("\n%s\n", fails?"SOME FAILED":"ALL PASSED"); return fails;
}
