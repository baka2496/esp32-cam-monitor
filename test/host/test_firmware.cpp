// Compile the actual firmware sources against deterministic hardware/socket doubles.
#include <cassert>
#include <iostream>
#include <map>
#include "esp_camera.h"
#include "../../src/scheduler.h"
#undef BOT_TOKEN
#undef CHAT_ID
#undef MCP_AUTH_TOKEN
#undef DEVICE_NAME
#undef STREAM_TOKEN
#undef CAMERA_ROTATE_CW
#define BOT_TOKEN "host-test-bot-token"
#define CHAT_ID "host-test-chat"
#define MCP_AUTH_TOKEN "host-test-token-not-a-secret-123456"
#define DEVICE_NAME ""
#define CAMERA_ROTATE_CW 0
#define STREAM_TOKEN "host-stream-key-0123456789"
// Runtime switch so one binary can test both normal and Hermes send-only modes.
static bool hostTelegramCommands=true;
#undef TELEGRAM_COMMANDS
#define TELEGRAM_COMMANDS hostTelegramCommands
#include "../../src/device_identity.cpp"
#include "../../src/gray_image.cpp"
#include "../../src/camera.cpp"
#include "../../src/device_control.cpp"
#include "../../src/telegram.cpp"
#include "../../src/mcp_server.cpp"
#include "../../src/scheduler.cpp"
#include "../../src/stream_logic.cpp"

static PersonDetectionResult nextDetection;
static float calledMinimum=0,calledMargin=0;
static int inferenceCalls=0;
static bool leavesAfterFirstLook=false;
static int onlyFirstHits=0;  // >0: this many hits, then "no person"
static int personStep=-1;  // >=0: someone is in view and has moved since the last look
static void usualView(uint8_t* cells) { for(int i=0;i<kSceneCells;++i) cells[i]=40+i%50; }
static void viewWithPerson(uint8_t* cells,int step) {
    usualView(cells);
    for(int y=3;y<9;++y) for(int x=0;x<2;++x) cells[y*kSceneGrid+(step*3+x)%kSceneGrid]=200;
}
PersonDetectionResult runPersonDetection(float minimum,float margin) {
    if(personStep>=0) viewWithPerson(nextDetection.scene,personStep++); else usualView(nextDetection.scene);
    ++inferenceCalls; calledMinimum=minimum; calledMargin=margin;
    delay(nextDetection.durationMs);
    if(leavesAfterFirstLook) { const auto seen=nextDetection; personStep=-1; return seen; }
    if(onlyFirstHits>0 && --onlyFirstHits==0) {
        const PersonDetectionResult hit=nextDetection;
        nextDetection={true,false,0.46f,0.54f,5600,"","no person"};
        return hit;
    }
    return nextDetection;
}

static sensor_t sensor;
static camera_config_t config;
static int initCount=0, resizeCount=0, getCount=0, returnCount=0;
static int failedGetCount=0;
static bool failRegister=false, failCapture=false, badFormat=false, failResize=false;
static int corruptFrames=0;  // next N JPEG frames come back truncated (no end marker)
static std::map<std::string,int> registers;
static uint8_t pixels[96*96];
static uint8_t jpegBytes[1541];
static uint8_t brokenJpeg[1541];
static camera_fb_t frame;
sensor_t* esp_camera_sensor_get() { return &sensor; }
static int failInits=0;
esp_err_t esp_camera_init(const camera_config_t* c) {
    config=*c; ++initCount; sensor.status.framesize=c->frame_size;
    pinLevels[PWDN_GPIO_NUM]=LOW; // The real driver powers the sensor up before probing it.
    return failInits>0 && failInits-- ? 0x105 : ESP_OK;
}
esp_err_t esp_camera_deinit() { return ESP_OK; }
camera_fb_t* esp_camera_fb_get() {
    ++getCount;
    if(failCapture) { ++failedGetCount; return nullptr; }
    const bool gray=config.pixel_format==PIXFORMAT_GRAYSCALE;
    size_t width=96,height=96;
    if(!gray) {
        if(sensor.status.framesize==FRAMESIZE_UXGA) { width=1600; height=1200; }
        else if(sensor.status.framesize==FRAMESIZE_XGA) { width=1024; height=768; }
        else if(sensor.status.framesize==FRAMESIZE_VGA) { width=640; height=480; }
        else if(sensor.status.framesize==FRAMESIZE_HD) { width=1280; height=720; }
        else if(sensor.status.framesize==FRAMESIZE_CIF) { width=400; height=296; }
        else if(sensor.status.framesize==FRAMESIZE_HVGA) { width=480; height=320; }
        else if(sensor.status.framesize==FRAMESIZE_QVGA) { width=320; height=240; }
        else { width=800; height=600; }
    }
    if(!gray) { mockJpegWidth=width; mockJpegHeight=height; }
    const bool broken=!gray && corruptFrames>0;
    if(broken) --corruptFrames;
    frame={gray?pixels:(broken?brokenJpeg:jpegBytes),gray?sizeof(pixels):size_t(1541),width,height,
           badFormat?PIXFORMAT_GRAYSCALE:config.pixel_format};
    return &frame;
}
void esp_camera_fb_return(camera_fb_t*) { ++returnCount; }

#define REGISTER(field) sensor.set_##field=[](sensor_t*,int value) { registers[#field]=value; return failRegister?-1:0; }
static void setupSensor() {
    sensor.set_framesize=[](sensor_t* s,framesize_t size) { ++resizeCount; if(failResize)return -1; s->status.framesize=size; return 0; };
    REGISTER(brightness); REGISTER(contrast); REGISTER(saturation); REGISTER(ae_level);
    REGISTER(quality); REGISTER(aec2); REGISTER(exposure_ctrl); REGISTER(gain_ctrl);
    REGISTER(whitebal); REGISTER(awb_gain); REGISTER(wb_mode); REGISTER(bpc);
    REGISTER(wpc); REGISTER(raw_gma); REGISTER(lenc); REGISTER(aec_value);
    sensor.set_gainceiling=[](sensor_t*,gainceiling_t value) { registers["gainceiling"]=value; return failRegister?-1:0; };
    for(size_t i=0;i<sizeof(pixels);++i) pixels[i]=uint8_t(i);
    for(size_t i=0;i<sizeof(jpegBytes);++i) jpegBytes[i]=uint8_t(i*7);
    jpegBytes[0]=0xFF; jpegBytes[1]=0xD8; jpegBytes[sizeof(jpegBytes)-2]=0xFF; jpegBytes[sizeof(jpegBytes)-1]=0xD9;
    memcpy(brokenJpeg,jpegBytes,sizeof(brokenJpeg)); brokenJpeg[sizeof(brokenJpeg)-1]=0x12;
}

static void testCamera() {
    setupSensor();
    assert(cameraInit());
    assert(config.frame_size==FRAMESIZE_UXGA);
    assert(registers["brightness"]==0 && registers["ae_level"]==1);
    assert(registers["gainceiling"]==GAINCEILING_16X && registers["quality"]==8);
    for(const char* key:{"exposure_ctrl","gain_ctrl","whitebal","awb_gain","lenc"}) assert(registers[key]==1);
    const int initialInit=initCount, initialResize=resizeCount;
    auto fb=capturePhoto(FRAMESIZE_SVGA); assert(fb); esp_camera_fb_return(fb);
    assert(initCount==initialInit && resizeCount==initialResize);
    assert(getCount==returnCount);
    jpegLightSequence={{40,40,40},{70,70,70},{100,100,100},{140,140,140},{140,140,140},{140,140,140},{140,140,140}};
    jpegSampleIndex=0;
    fb=capturePhoto(FRAMESIZE_SVGA); assert(fb); esp_camera_fb_return(fb);
    assert(lastJpegLight[0]==140); // A light change must settle even without a mode/settings change.
    jpegLightSequence.clear();
    CameraSettings tuned=cameraSettings(); tuned.exposureLevel=-1;
    assert(cameraSetSettings(tuned));
    const unsigned long changedAt=millis();
    fb=capturePhoto(FRAMESIZE_SVGA); assert(fb); esp_camera_fb_return(fb);
    assert(millis()-changedAt>=2000); // New settings need a full sensor adaptation period.
    const unsigned long steadyAt=millis();
    fb=capturePhoto(FRAMESIZE_SVGA); assert(fb); esp_camera_fb_return(fb);
    assert(millis()-steadyAt<2000); // Steady captures must keep the short path.
    jpegLightSequence={{20,30,20},{40,50,30},{80,80,60},{120,120,100},{140,140,120},{143,143,123},{143,143,123},{143,143,123},{143,143,123}};
    jpegSampleIndex=0;
    assert(cameraSetSettings(tuned));
    fb=capturePhoto(FRAMESIZE_SVGA); assert(fb); esp_camera_fb_return(fb);
    assert(lastJpegLight[0]>=140 && lastJpegLight[2]>=120);
    jpegLightSequence.clear(); alternatingJpegLight=true;
    assert(cameraSetSettings(tuned));
    const unsigned long unstableAt=millis();
    fb=capturePhoto(FRAMESIZE_SVGA); assert(fb); esp_camera_fb_return(fb);
    assert(millis()-unstableAt>=10000 && millis()-unstableAt<12000);
    alternatingJpegLight=false; failJpegDecode=true;
    assert(cameraSetSettings(tuned)); assert(!capturePhoto(FRAMESIZE_SVGA));
    failJpegDecode=false;
    uint8_t gray[96*96];
    assert(captureGray96(gray,sizeof(gray)));
    const int grayInit=initCount;
    assert(captureGray96(gray,sizeof(gray)) && initCount==grayInit);
    assert(registers["ae_level"]==-1 && gray[177]==uint8_t(177));
    fb=capturePhoto(FRAMESIZE_UXGA); assert(fb && fb->width==1600); esp_camera_fb_return(fb);
    assert(registers["ae_level"]==-1 && initCount==grayInit+1);
    tuned.jpegQuality=7; assert(!cameraSetSettings(tuned));
    tuned=cameraSettings(); tuned.gainCeiling=7; assert(!cameraSetSettings(tuned));
    tuned=cameraSettings(); tuned.brightness=1;
    failRegister=true; assert(!cameraSetSettings(tuned)); failRegister=false;
    assert(cameraSettings().brightness==0);
    fb=capturePhoto(FRAMESIZE_SVGA); assert(fb && registers["brightness"]==0); esp_camera_fb_return(fb);
    badFormat=true; assert(!capturePhoto(FRAMESIZE_SVGA)); badFormat=false;
    failResize=true; assert(!capturePhoto(FRAMESIZE_UXGA)); failResize=false;
    failCapture=true;
    assert(!capturePhoto(FRAMESIZE_SVGA));
    assert(!captureGray96(gray,sizeof(gray)));
    failCapture=false;
    assert(getCount==returnCount+failedGetCount); // Every successfully acquired frame was returned.
    assert(!captureGray96(gray,12));
    assert(!capturePhoto(FRAMESIZE_96X96));
    esp_camera_deinit(); g_cameraReady=false; hasPsram=false;
    fb=capturePhoto(FRAMESIZE_UXGA); assert(fb && sensor.status.framesize==FRAMESIZE_CIF); esp_camera_fb_return(fb);
    hasPsram=true; g_cameraReady=false; assert(cameraInit());
    std::cout<<"camera: auto controls, lazy modes, fresh frames, rollback and PSRAM fallback passed\n";
}

static SchedulerState state;
static JsonDocument snapshot() {
    JsonDocument result; deviceStatus(result.to<JsonObject>(),state); return result;
}
static bool configure(const char* group,const std::string& json,String& error) {
    JsonDocument args; assert(!deserializeJson(args,json));
    return deviceConfigure(group,args.as<JsonObjectConst>(),state,error);
}
static std::string jsonText(const JsonDocument& value) {
    std::string text; serializeJson(value,text); return text;
}
static void goodDetection() {
    nextDetection={true,true,0.85f,0.15f,5600,"","person=0.85 no_person=0.15"};
    personStep=0;
}
static void emptyRoom() {
    nextDetection={true,false,0.2f,0.8f,5600,"","no person"};
    personStep=-1;
}
static void testSharedControl() {
    preferencesData.clear();
    assert(deviceControlInit(state));
    String error;
    auto defaults=snapshot();
    assert(defaults["free_heap_bytes"]==123456 && defaults["free_psram_bytes"]==2345678);
    preferencesFailSave=true;
    assert(!configure("monitor","{\"monitor_enabled\":false}",error));
    assert(preferencesData.empty() && snapshot()["settings_persisted"]==false);
    preferencesFailSave=false;
    assert(configure("monitor","{\"monitor_enabled\":false}",error));
    assert(snapshot()["settings_persisted"]==true && preferencesWrites>0);
    assert(configure("camera","{\"brightness\":2,\"contrast\":-1,\"exposure_level\":1,\"jpeg_quality\":12}",error));
    assert(configure("monitor","{\"monitor_enabled\":true,\"ai_enabled\":true,\"monitor_interval_sec\":31,\"ai_interval_sec\":23}",error));
    assert(configure("detection","{\"person_min_score\":0.8,\"person_score_margin\":0.3,\"alert_cooldown_sec\":60}",error));
    const auto saved=preferencesData;
    assert(saved.size()==1 && saved.begin()->second.size()<=1024);
    const size_t savedWrites=preferencesWrites;
    assert(configure("detection","{\"person_min_score\":0.8}",error));
    assert(preferencesWrites==savedWrites); // An unchanged command must not wear NVS.
    state=SchedulerState{};
    CameraSettings neutral; assert(cameraSetSettings(neutral));
    assert(deviceControlInit(state));
    assert(state.monitorEnabled && state.aiEnabled && state.monitorIntervalSec==31 && state.aiIntervalSec==23);
    assert(cameraSettings().brightness==2 && cameraSettings().contrast==-1 && cameraSettings().jpegQuality==12);
    auto restored=snapshot();
    assert(restored["person_min_score"].as<float>()==0.8f && restored["person_score_margin"].as<float>()==0.3f);
    assert(restored["alert_cooldown_sec"]==60 && restored["settings_persisted"]==true);
    const std::string before=jsonText(restored);
    for(const auto& invalid:std::vector<std::pair<const char*,std::string>>{
        {"camera","{\"brightness\":1,\"jpeg_quality\":7}"},{"camera","{\"gain_ceiling\":true}"},
        {"monitor","{\"monitor_enabled\":false,\"ai_interval_sec\":2}"},{"monitor","{\"ai_enabled\":1}"},
        {"detection","{\"person_min_score\":true}"},{"detection","{\"person_min_score\":1.1}"},
        {"detection","{\"person_score_margin\":-0.1}"},{"detection","{\"alert_cooldown_sec\":1.5}"},
        {"detection","{\"alert_cooldown_sec\":86401}"},{"detection","{}"},{"detection","{\"typo\":0}"}}) {
        assert(!configure(invalid.first,invalid.second,error));
        assert(preferencesData==saved && state.monitorEnabled && cameraSettings().brightness==2);
    }
    assert(jsonText(snapshot())==before);
    JsonDocument nonfinite;
    nonfinite["person_min_score"]=std::numeric_limits<float>::infinity();
    assert(!deviceConfigure("detection",nonfinite.as<JsonObjectConst>(),state,error));
    nonfinite["person_min_score"]=std::numeric_limits<float>::quiet_NaN();
    assert(!deviceConfigure("detection",nonfinite.as<JsonObjectConst>(),state,error));
    preferencesFailSave=true;
    assert(!configure("monitor","{\"monitor_enabled\":false,\"ai_interval_sec\":44}",error));
    assert(state.monitorEnabled && state.aiIntervalSec==23 && preferencesData==saved);
    assert(!configure("camera","{\"brightness\":-2}",error));
    assert(cameraSettings().brightness==2 && preferencesData==saved);
    assert(!configure("detection","{\"person_min_score\":0.1}",error));
    assert(snapshot()["person_min_score"].as<float>()==0.8f);
    preferencesFailSave=false;
    failRegister=true;
    assert(!configure("camera","{\"brightness\":-2}",error));
    failRegister=false;
    assert(cameraSettings().brightness==2 && preferencesData==saved);
    assert(deviceControlInit(state));
    assert(deviceActionReady(error)); deviceActionDone();
    assert(!deviceActionReady(error)); delay(2999); assert(!deviceActionReady(error));
    delay(1); assert(deviceActionReady(error));
    // Corrupt or unavailable storage must be visible, never silently applied.
    preferencesData.begin()->second={'{'};
    assert(!deviceControlInit(state));
    assert(snapshot()["settings_error"].as<std::string>().size()>0);
    preferencesData=saved;
    preferencesFailOpen=true; assert(!deviceControlInit(state));
    assert(!configure("monitor","{\"monitor_enabled\":true}",error));
    preferencesFailOpen=false; assert(deviceControlInit(state));
    goodDetection();
    assert(deviceDetect(error));
    assert(calledMinimum==0.8f && calledMargin==0.3f);
    JsonDocument detection; deviceDetectionStatus(detection.to<JsonObject>());
    assert(detection["available"]==true && detection["success"]==true);
    nextDetection.success=false; nextDetection.error="model invocation failed";
    assert(!deviceDetect(error));
    detection.clear(); deviceDetectionStatus(detection.to<JsonObject>());
    assert(detection["available"]==true && detection["success"]==false);
    assert(detection["person_detected"].isNull());
    assert(snapshot()["health"]["inference"]["success"]==false);
    const auto beforeFailedInference=telegramRequests.size();
    deviceRunScheduledAI(); assert(telegramRequests.size()==beforeFailedInference);
    goodDetection();
    auto fb=deviceCapture(FRAMESIZE_SVGA); assert(fb); esp_camera_fb_return(fb);
    assert(snapshot()["health"]["camera"]["success"]==true);
    failCapture=true; assert(!deviceCapture(FRAMESIZE_SVGA)); failCapture=false;
    assert(snapshot()["health"]["camera"]["success"]==false);
    telegramConnectSuccess=false;
    assert(!deviceSendPhoto(FRAMESIZE_SVGA,"test",error));
    telegramConnectSuccess=true;
    assert(snapshot()["health"]["telegram"]["success"]==false);
    telegramWriteLimit=73;
    assert(deviceSendPhoto(FRAMESIZE_UXGA,"host photo",error));
    assert(telegramRequests.back().find(std::string(reinterpret_cast<char*>(jpegBytes),1541))!=std::string::npos);
    assert(snapshot()["health"]["telegram"]["success"]==true);
    assert(snapshot()["health"]["telegram"]["error"].isNull());
    assert(!snapshot()["health"]["telegram"]["last_error"].isNull());
    assert(!snapshot()["health"]["telegram"]["last_error_uptime_sec"].isNull());
    telegramWriteLimit=0;
    const auto writeStarted=millis();
    assert(!deviceSendPhoto(FRAMESIZE_SVGA,"cannot write",error));
    assert(millis()-writeStarted>=10000);
    telegramWriteLimit=73;
    const auto sends=telegramRequests.size();
    emptyRoom(); deviceRunScheduledAI(); assert(telegramRequests.size()==sends);  // learns the usual view
    goodDetection(); deviceRunScheduledAI();
    assert(telegramRequests.size()==sends+1);
    deviceRunScheduledAI(); assert(telegramRequests.size()==sends+1);
    delay(60000); deviceRunScheduledAI(); assert(telegramRequests.size()==sends+2);
    assert(configure("detection","{\"alert_cooldown_sec\":0}",error));
    telegramConnectSuccess=false;
    deviceRunScheduledAI();
    assert(snapshot()["health"]["alert"]["success"]==false);
    assert(snapshot()["alert_cooldown_remaining_sec"]==0 && snapshot()["alert_retry_remaining_sec"].as<int>()>0);
    const auto captureBeforeRetry=getCount;
    deviceRunScheduledAI(); assert(getCount==captureBeforeRetry);
    telegramConnectSuccess=true; delay(30000);
    deviceRunScheduledAI(); assert(snapshot()["health"]["alert"]["success"]==true);
    assert(configure("monitor","{\"monitor_enabled\":false,\"ai_enabled\":false}",error));
    std::cout<<"shared control: validated atomic settings, NVS reboot/failure, health, detection and runtime alert cooldown passed\n";
}

static std::string mcpExchange(const std::string& body,const std::string& extra="",
                            const std::string& auth=MCP_AUTH_TOKEN,const std::string& verb="POST",
                            const std::string& host="192.168.2.50",uint32_t remote=0xc0a80202) {
    delay(100);
    auto socket=std::make_shared<SocketMock>();
    socket->remote=remote;
    socket->input=verb+" /mcp HTTP/1.1\r\nHost: "+host+"\r\nAuthorization: Bearer "+auth+
        "\r\nContent-Type: application/json\r\nContent-Length: "+std::to_string(body.size())+"\r\n"+extra+"\r\n"+body;
    pendingSocket=socket;
    assert(handleMcpClient(state));
    assert(!socket->open);
    return socket->output;
}
static JsonDocument payload(const std::string& response,int status=200) {
    assert(response.find("HTTP/1.1 "+std::to_string(status)+" ")==0);
    const size_t start=response.find("\r\n\r\n"); assert(start!=std::string::npos);
    const size_t lengthStart=response.find("Content-Length: ")+16;
    assert(std::stoul(response.substr(lengthStart))==response.size()-start-4);
    JsonDocument doc; assert(!deserializeJson(doc,response.substr(start+4))); return doc;
}
static std::string call(const std::string& name,const std::string& args="{}") {
    return "{\"jsonrpc\":\"2.0\",\"id\":1,\"method\":\"tools/call\",\"params\":{\"name\":\""+name+"\",\"arguments\":"+args+"}}";
}
static void testIdentity() {
    const auto originalMac=ESP.efuseMac;
    assert(deviceId()=="246f28a1b2c3");
    assert(deviceHostname()=="esp32cam-246f28a1b2c3");
    const auto originalHostname=deviceHostname();
    assert(deviceHostname()==originalHostname && deviceDisplayName()==originalHostname);
    assert(deviceTag().find(originalHostname)!=std::string::npos);
    ESP.efuseMac=0x0000060504030201ULL;
    assert(deviceId()=="010203040506"); // Leading zeros and low-byte-first factory MAC order.
    assert(deviceHostname()=="esp32cam-010203040506" && deviceHostname()!=originalHostname);
    ESP.efuseMac=originalMac;
    assert(deviceHostname()==originalHostname);
    assert(deviceMcpUrl()=="http://esp32cam-246f28a1b2c3.local/mcp");
    JsonDocument identity; deviceIdentityStatus(identity.to<JsonObject>());
    assert(identity["device_id"]=="246f28a1b2c3");
    assert(identity["device_name"]==originalHostname);
    assert(identity["hostname"]==originalHostname+".local");
    assert(identity["ip_address"]=="192.168.2.50");
    assert(identity["mcp_enabled"]==false && identity["mcp_url"].isNull());
    assert(identity["mcp_ip_url"].isNull());
    assert(deviceConnectionMessage().find("http://")==std::string::npos);
    std::cout<<"identity: unique stable full factory MAC, byte order, leading zeros and disabled metadata passed\n";
}

static void testMcp() {
    MDNS.beginSuccess=false;
    mcpInit();
    assert(mcpEnabled() && !mcpMdnsReady());
    auto noMdns=snapshot();
    assert(noMdns["mcp_enabled"]==true && noMdns["mdns_ready"]==false);
    assert(noMdns["mcp_url"].isNull());
    assert(deviceConnectionMessage().find(deviceMcpUrl())==std::string::npos);
    assert(deviceConnectionMessage().find("http://192.168.2.50/mcp")!=std::string::npos);
    assert(noMdns["mcp_ip_url"]=="http://192.168.2.50/mcp");
    MDNS.beginSuccess=true;
    mcpInit();
    assert(mcpEnabled() && mcpMdnsReady());
    assert(MDNS.hostname==deviceHostname() && MDNS.instance==deviceHostname());
    assert(MDNS.services.size()==1 && MDNS.services[0].name=="http");
    assert(MDNS.services[0].protocol=="tcp" && MDNS.services[0].port==80);
    assert(MDNS.txt["path"]=="/mcp" && MDNS.txt["id"]==deviceId() && MDNS.txt["name"]==deviceDisplayName());
    assert(!handleMcpClient(state));
    const std::string status=call("camera_status");
    const std::string ownHost=deviceHostname()+".local";
    for(const std::string& host:{ownHost,ownHost+":80",std::string("192.168.2.50:80")}) {
        auto own=payload(mcpExchange(status,"Origin: http://"+host+"\r\n",MCP_AUTH_TOKEN,"POST",host));
        assert(own["result"]["structuredContent"]["device_id"]==deviceId());
        assert(own["result"]["structuredContent"]["hostname"]==ownHost);
        assert(own["result"]["structuredContent"]["mcp_url"]==deviceMcpUrl());
    }
    payload(mcpExchange(status,"",MCP_AUTH_TOKEN,"POST","esp32cam-010203040506.local"),403);
    payload(mcpExchange(status,"Origin: http://esp32cam-010203040506.local\r\n"),403);
    payload(mcpExchange(status,"",MCP_AUTH_TOKEN,"POST","esp32cam.local"),403);
    payload(mcpExchange(status,"Origin: http://esp32cam.local\r\n"),403);
    payload(mcpExchange(status,"","wrong"),401);
    payload(mcpExchange(status,"Origin: https://evil.example\r\n"),403);
    payload(mcpExchange(status,"",MCP_AUTH_TOKEN,"POST","evil.example"),403);
    payload(mcpExchange(status,"",MCP_AUTH_TOKEN,"POST","192.168.2.50",0xc0a80301),403);
    payload(mcpExchange(status,"MCP-Protocol-Version: invalid\r\n"),400);
    payload(mcpExchange(status,"Transfer-Encoding: chunked\r\n"),400);
    payload(mcpExchange(status,"",MCP_AUTH_TOKEN,"GET"),405);
    payload(mcpExchange(std::string(2049,'x')),413);
    payload(mcpExchange(status,"Content-Length: 10\r\n"),400);
    payload(mcpExchange(status,"X-Padding: "+std::string(520,'x')+"\r\n"),431);
    assert(payload(mcpExchange("[1,2]"))["error"]["code"]==-32600);
    assert(payload(mcpExchange("{"))["error"]["code"]==-32700);
    assert(payload(mcpExchange("{\"jsonrpc\":\"2.0\",\"id\":1,\"method\":\"unknown\"}"))["error"]["code"]==-32601);
    for(const char* version:{"2025-03-26","2025-06-18","2025-11-25"}) {
        const auto request=std::string("{\"jsonrpc\":\"2.0\",\"id\":0,\"method\":\"initialize\",\"params\":{\"protocolVersion\":\"")+version+"\"}}";
        auto initialized=payload(mcpExchange(request));
        assert(initialized["result"]["protocolVersion"]==version);
        assert(initialized["result"]["serverInfo"]["name"]==deviceHostname());
        assert(initialized["result"]["serverInfo"]["version"]=="1.1.0");
    }
    const auto notification=mcpExchange("{\"jsonrpc\":\"2.0\",\"method\":\"notifications/initialized\"}");
    assert(notification.find("HTTP/1.1 202 ")==0 && notification.back()=='\n');
    assert(payload(mcpExchange("{\"jsonrpc\":\"2.0\",\"id\":\"list\",\"method\":\"tools/list\"}"))["result"]["tools"].size()==9);
    assert(payload(mcpExchange(status))["result"]["structuredContent"]["automatic_exposure"]==true);
    for(const std::string args:{"{\"jpeg_quality\":7}","{\"gain_ceiling\":7}","{\"manual_exposure\":1201}","{\"manual_exposure\":-1}","{\"preset\":\"dusk\"}","{\"preset\":1}","{\"brightness\":true}","{\"contrast\":1.5}","{\"typo\":0}","{}","[]","null"})
        assert(payload(mcpExchange(call("camera_configure",args)))["error"]["code"]==-32602);
    for(const std::string args:{"{\"ai_interval_sec\":2}","{\"monitor_interval_sec\":86401}","{\"ai_enabled\":1}"})
        assert(payload(mcpExchange(call("monitor_configure",args)))["error"]["code"]==-32602);
    for(const std::string args:{"{\"person_min_score\":true}","{\"person_min_score\":-0.1}","{\"person_score_margin\":1.01}","{\"alert_cooldown_sec\":86401}","{\"alert_cooldown_sec\":0.5}","{\"person_min_score\":\"0.8\"}","{}"})
        assert(payload(mcpExchange(call("detection_configure",args)))["error"]["code"]==-32602);
    assert(payload(mcpExchange(call("monitor_configure","{\"monitor_enabled\":true,\"ai_interval_sec\":86400}")))["result"]["structuredContent"]["monitor_enabled"]==true);
    assert(state.monitorEnabled && state.aiIntervalSec==86400);
    assert(payload(mcpExchange(call("camera_capture")))["result"]["isError"]==true);
    delay(3000);
    assert(payload(mcpExchange(call("camera_configure","{\"brightness\":1}")))["result"]["structuredContent"]["brightness"]==1);
    delay(3000);
    const int before=getCount-returnCount;
    auto image=payload(mcpExchange(call("camera_capture","{\"resolution\":\"uxga\"}")));
    assert(image["result"]["content"][0]["type"]=="image");
    assert(image["result"]["structuredContent"]["device_id"]==deviceId());
    assert(image["result"]["structuredContent"]["device_name"]==deviceDisplayName());
    const std::string encoded=image["result"]["content"][0]["data"];
    assert(encoded.size()==((1541+2)/3)*4 && encoded.substr(0,8)=="/9gOFRwj" && encoded.back()=='=');
    assert(getCount-returnCount==before);
    delay(3000); failCapture=true;
    assert(payload(mcpExchange(call("camera_capture")))["result"]["isError"]==true); failCapture=false;
    delay(3000);
    assert(payload(mcpExchange(call("detection_configure","{\"person_min_score\":0.75,\"person_score_margin\":0.25,\"alert_cooldown_sec\":7}")))["result"]["structuredContent"]["alert_cooldown_sec"]==7);
    delay(3000); goodDetection();
    auto detected=payload(mcpExchange(call("detection_run")));
    assert(detected["result"]["structuredContent"]["success"]==true);
    assert(detected["result"]["structuredContent"]["device_id"]==deviceId());
    assert(detected["result"]["structuredContent"]["device_name"]==deviceDisplayName());
    const auto previousInferences=inferenceCalls;
    assert(payload(mcpExchange(call("detection_status")))["result"]["structuredContent"]["success"]==true);
    assert(inferenceCalls==previousInferences); // Read-only calls neither run inference nor consume cooldown.
    assert(payload(mcpExchange(call("camera_status")))["result"]["structuredContent"]["free_heap_bytes"]==123456);
    delay(3000); nextDetection.success=false; nextDetection.error="inference failed";
    assert(payload(mcpExchange(call("detection_run")))["result"]["isError"]==true);
    auto failed=payload(mcpExchange(call("detection_status")));
    assert(failed["result"]["structuredContent"]["success"]==false && failed["result"]["structuredContent"]["person_detected"].isNull());
    delay(3000); goodDetection();
    const auto beforeSend=telegramRequests.size();
    auto sent=payload(mcpExchange(call("camera_send_telegram","{\"resolution\":\"vga\"}")));
    assert(sent["result"]["isError"]!=true && telegramRequests.size()==beforeSend+1);
    assert(sent["result"]["structuredContent"]["device_id"]==deviceId());
    assert(sent["result"]["structuredContent"]["device_name"]==deviceDisplayName());
    // The caption says who asked for the photo in plain words, and test shots say so:
    // an unexplained "MCP" caption once looked like the camera kept taking photos by itself.
    auto lastCaptionHas=[](const char* text) { return telegramRequests.back().find(text)!=std::string::npos; };
    assert(lastCaptionHas("📷 手動拍照（由電腦或 Hermes 下指令）") && !lastCaptionHas("MCP") && !lastCaptionHas("測試"));
    delay(3000);
    assert(payload(mcpExchange(call("camera_send_telegram","{\"resolution\":\"vga\",\"test\":true}")))["result"]["isError"]!=true);
    assert(lastCaptionHas("🧪 測試照片（檢查傳送，可以刪除）") && !lastCaptionHas("手動拍照") && !lastCaptionHas("MCP"));
    delay(3000);
    assert(payload(mcpExchange(call("camera_send_telegram","{\"test\":false}")))["result"]["isError"]!=true && lastCaptionHas("手動拍照"));
    const auto beforeBadTest=telegramRequests.size();
    assert(payload(mcpExchange(call("camera_send_telegram","{\"test\":\"yes\"}")))["error"]["code"]==-32602);
    assert(telegramRequests.size()==beforeBadTest);
    delay(3000); telegramConnectSuccess=false;
    assert(payload(mcpExchange(call("camera_send_telegram")))["result"]["isError"]==true);
    telegramConnectSuccess=true;
    // Invalid camera settings must not have any side effects.
    assert(cameraSettings().brightness==1);
    std::cout<<"MCP: auth, subnet, Origin/Host, limits, lifecycle, schemas, atomic controls, rate limit and streamed images passed\n";
}

static String telegramCommand(const String& command,bool wait=true,const String& chat=CHAT_ID) {
    delay(wait?3000:1000);
    const size_t before=telegramReplies.size();
    telegramPending.push_back({chat,command}); handleTelegramMessages(state);
    String reply;
    for(size_t i=before;i<telegramReplies.size();++i) { reply+=telegramReplies[i]; reply+='\n'; }
    return reply;
}
static void testTelegram() {
    WiFiClientSecure client; telegramInit(client);
    String error; assert(deviceControlInit(state));
    assert(configure("monitor","{\"monitor_enabled\":false,\"ai_enabled\":false}",error));
    const auto writes=preferencesWrites;
    assert(telegramCommand("/monitor_on",true,"unauthorized").empty());
    assert(preferencesWrites==writes && !state.monitorEnabled);
    auto help=telegramCommand("/start");
    assert(help.startsWith(deviceTag().c_str()));
    for(const char* command:{"/photo","/camera","/monitor","/detect","/detect_status","/detect_config","/ai_on","/ai_off","/monitor_interval","/status"})
        assert(help.find(command)!=std::string::npos);
    telegramCommand("/monitor_on"); assert(state.monitorEnabled);
    telegramCommand("/monitor_off"); assert(!state.monitorEnabled);
    telegramCommand("/ai_on"); assert(state.aiEnabled);
    telegramCommand("/ai_off"); assert(!state.aiEnabled);
    telegramCommand("/monitor_interval 34"); assert(state.monitorIntervalSec==34);
    telegramCommand("/ai_interval 19"); assert(state.aiIntervalSec==19);
    const auto beforeInvalid=preferencesWrites;
    for(const char* command:{"/monitor_interval 2","/ai_interval 86401","/monitor_interval 10abc","/ai_interval 999999999999999999999999","/monitor_interval_bad 20","/detect_config {\"person_min_score\":true}","/camera {\"brightness\":1,\"jpeg_quality\":7}"})
        telegramCommand(command);
    assert(preferencesWrites==beforeInvalid && state.monitorIntervalSec==34 && state.aiIntervalSec==19);
    telegramCommand("/camera {\"brightness\":-1,\"saturation\":1,\"gain_ceiling\":4}");
    assert(cameraSettings().brightness==-1 && cameraSettings().saturation==1 && cameraSettings().gainCeiling==4);
    telegramCommand("/monitor {\"monitor_interval_sec\":36,\"ai_interval_sec\":21}");
    assert(state.monitorIntervalSec==36 && state.aiIntervalSec==21);
    telegramCommand("/detect_config {\"person_min_score\":0.9,\"person_score_margin\":0.4,\"alert_cooldown_sec\":25}");
    assert(snapshot()["alert_cooldown_sec"]==25 && std::abs(snapshot()["person_min_score"].as<float>()-0.9f)<0.00001f);
    assert(payload(mcpExchange(call("camera_status")))["result"]["structuredContent"]["brightness"]==-1);
    delay(3000);
    assert(payload(mcpExchange(call("camera_configure","{\"contrast\":2}")))["result"]["isError"]!=true);
    telegramCommand("/camera {\"contrast\":-2}",false); // MCP and Telegram share one action limit.
    assert(cameraSettings().contrast==2);
    auto status=telegramCommand("/status");
    assert(status.startsWith(deviceTag().c_str()));
    assert(status.find(deviceId())!=std::string::npos);
    assert(status.find(deviceMcpUrl())!=std::string::npos);
    assert(status.find("http://192.168.2.50/mcp")!=std::string::npos);
    for(const char* key:{"亮度","剩餘記憶體","最低分數","警報冷卻","執行紀錄","最近偵測"})
        assert(status.find(key)!=std::string::npos);
    goodDetection(); telegramCommand("/detect");
    assert(std::abs(calledMinimum-0.9f)<0.00001f && std::abs(calledMargin-0.4f)<0.00001f);
    const int runs=inferenceCalls; auto detected=telegramCommand("/detect_status",false);
    assert(detected.find("有人分數")!=std::string::npos && inferenceCalls==runs);
    nextDetection.success=false; nextDetection.error="inference failed";
    assert(telegramCommand("/detect").find("inference failed")!=std::string::npos);
    auto failed=telegramCommand("/detect_status");
    assert(failed.find("偵測失敗")!=std::string::npos && failed.find("有人分數")==std::string::npos);
    for(const char* resolution:{"vga","svga","xga","hd","uxga"}) {
        const auto count=telegramRequests.size();
        telegramCommand(String("/photo ")+resolution);
        assert(telegramRequests.size()==count+1);
        assert(telegramRequests.back().find(deviceTag())!=std::string::npos);
    }
    const auto count=telegramRequests.size(); telegramCommand("/photo");
    assert(telegramRequests.back().find("📷 手動拍照（從 Telegram 下指令）")!=std::string::npos);
    assert(telegramRequests.size()==count+1);
    telegramCommand("/photo invalid"); assert(telegramRequests.size()==count+1);
    delay(3000);
    telegramPending.push_back({CHAT_ID,"/photo"}); telegramPending.push_back({CHAT_ID,"/photo"});
    handleTelegramMessages(state); assert(telegramRequests.size()==count+2);
    const auto beforeBusyReply=telegramReplies.size();
    handleTelegramMessages(state); assert(telegramRequests.size()==count+2);
    assert(telegramReplies.size()==beforeBusyReply+1 && telegramReplies.back().find("Busy")!=std::string::npos);
    delay(3000);
    telegramPending.push_back({CHAT_ID,"/status"}); telegramPending.push_back({CHAT_ID,"/detect_status"});
    const auto beforeBatch=telegramReplies.size();
    handleTelegramMessages(state); assert(telegramReplies.size()==beforeBatch+1);
    handleTelegramMessages(state); assert(telegramReplies.size()==beforeBatch+2);
    telegramConnectSuccess=false;
    assert(!telegramCommand("/photo").empty()); telegramConnectSuccess=true;
    assert(!snapshot()["health"]["telegram"]["last_error"].isNull());
    preferencesFailSave=true;
    telegramCommand("/monitor_on"); assert(!state.monitorEnabled);
    preferencesFailSave=false;
    state=SchedulerState{}; assert(deviceControlInit(state));
    assert(cameraSettings().brightness==-1 && cameraSettings().contrast==2);
    assert(state.monitorIntervalSec==36 && state.aiIntervalSec==21 && !state.monitorEnabled && !state.aiEnabled);
    assert(snapshot()["alert_cooldown_sec"]==25);
    for(const auto& reply:telegramReplies) assert(reply.startsWith(deviceTag().c_str()));
    std::cout<<"Telegram: authorization, all old/new commands, strict arguments, MCP parity, cross-interface cooldown and persisted reboot passed\n";
}

// User rule: the camera must never show any light (covert placement in a dim room).
static void testLightsOff() {
    pinLevels[FLASH_LED_GPIO]=HIGH; pinLevels[RED_LED_GPIO]=LOW; // Worst case: both lit.
    cameraLightsOff();
    assert(pinModes[FLASH_LED_GPIO]==OUTPUT && pinLevels[FLASH_LED_GPIO]==LOW);   // flash is active high
    assert(pinModes[RED_LED_GPIO]==OUTPUT && pinLevels[RED_LED_GPIO]==HIGH);      // red LED is active low
    std::cout<<"lights: flash LED (GPIO4) driven low and red LED (GPIO33) driven high at boot passed\n";
}

static void testNightCamera() {
    setupSensor(); g_cameraReady=false; assert(cameraInit());
    CameraSettings night=cameraSettings();
    night.gainCeiling=GAINCEILING_128X; night.exposureLevel=2;
    assert(cameraSetSettings(night) && registers["gainceiling"]==GAINCEILING_128X && registers["ae_level"]==2);
    assert(registers["exposure_ctrl"]==1); // Automatic exposure unless manual is requested.
    night.manualExposure=800; assert(cameraSetSettings(night));
    assert(registers["exposure_ctrl"]==0 && registers["aec_value"]==800);
    night.manualExposure=kMaxManualExposure; assert(cameraSetSettings(night) && registers["aec_value"]==1200);
    for(int bad:{-1,1201}) { CameraSettings wrong=night; wrong.manualExposure=bad; assert(!cameraSetSettings(wrong)); }
    night.manualExposure=0; assert(cameraSetSettings(night) && registers["exposure_ctrl"]==1);
    assert(cameraSetSettings(CameraSettings()));
    // Live frames: leave grayscale, use VGA, copy into a reused buffer, return every frame.
    uint8_t gray[96*96]; assert(captureGray96(gray,sizeof(gray)));
    const int takesBefore=hostCameraMutex.takes;
    uint8_t* buffer=nullptr; size_t capacity=0,length=0;
    const int gets=getCount, returns=returnCount;
    assert(cameraStreamFrame(buffer,capacity,length));
    assert(config.pixel_format==PIXFORMAT_JPEG && sensor.status.framesize==kStreamFrameSize);
    assert(length==1541 && capacity==1541 && !memcmp(buffer,jpegBytes,length));
    assert(registers["quality"]==kStreamJpegQuality && kStreamJpegQuality>cameraSettings().jpegQuality);
    uint8_t* firstBuffer=buffer;
    assert(cameraStreamFrame(buffer,capacity,length) && buffer==firstBuffer && capacity==1541);
    assert(hostCameraMutex.takes>takesBefore && hostCameraMutex.depth==0); // Locked and released.
    failCapture=true; assert(!cameraStreamFrame(buffer,capacity,length)); failCapture=false;
    badFormat=true; assert(!cameraStreamFrame(buffer,capacity,length)); badFormat=false;
    // A broken frame is dropped and grabbed again; two in a row fail this frame.
    {
        const unsigned long badBefore=cameraStreamBadFrames();
        const int g0=getCount, r0=returnCount;
        corruptFrames=1; length=0;
        assert(cameraStreamFrame(buffer,capacity,length) && !memcmp(buffer,jpegBytes,length));
        assert(getCount-g0==2 && returnCount-r0==2 && cameraStreamBadFrames()==badBefore+1);
        corruptFrames=2;
        assert(!cameraStreamFrame(buffer,capacity,length) && cameraStreamBadFrames()==badBefore+3);
        assert(corruptFrames==0 && getCount-returnCount==g0-r0); // every grabbed frame returned
        assert(cameraStreamFrame(buffer,capacity,length));       // next good frame is fine
    }
    // JPEG completeness check itself.
    {
        const uint8_t ok[]={0xFF,0xD8,1,2,3,0xFF,0xD9};
        const uint8_t padded[]={0xFF,0xD8,1,2,0xFF,0xD9,0,0,0,0};
        const uint8_t noEnd[]={0xFF,0xD8,1,2,3,4,5};
        const uint8_t noStart[]={0x00,0xD8,1,2,3,0xFF,0xD9};
        const uint8_t allZero[]={0,0,0,0,0,0,0,0};
        assert(cameraJpegLooksComplete(ok,sizeof(ok)) && cameraJpegLooksComplete(padded,sizeof(padded)));
        assert(!cameraJpegLooksComplete(noEnd,sizeof(noEnd)) && !cameraJpegLooksComplete(noStart,sizeof(noStart)));
        assert(!cameraJpegLooksComplete(allZero,sizeof(allZero)) && !cameraJpegLooksComplete(ok,3));
        assert(!cameraJpegLooksComplete(nullptr,10));
    }
    const int getsBeforePhoto=getCount;
    auto fb=capturePhoto(FRAMESIZE_UXGA); assert(fb); esp_camera_fb_return(fb);
    // Photo restores the saved quality and discards buffered stream-quality frames.
    assert(registers["quality"]==cameraSettings().jpegQuality && getCount-getsBeforePhoto>1);
    const int getsBeforeStreamSwitch=getCount;
    assert(cameraStreamFrame(buffer,capacity,length) && registers["quality"]==kStreamJpegQuality);
    assert(getCount-getsBeforeStreamSwitch==2); // Discards one stale photo-quality frame before sending.
    const int getsBeforeSteadyStream=getCount;
    registers["quality"]=-1; assert(cameraStreamFrame(buffer,capacity,length) && registers["quality"]==-1); // no rewrite per frame
    assert(getCount-getsBeforeSteadyStream==1); // Steady streaming grabs one frame with no extra discard.
    fb=capturePhoto(FRAMESIZE_UXGA); assert(fb); esp_camera_fb_return(fb);  // so the next stream frame must resize
    failResize=true; assert(!cameraStreamFrame(buffer,capacity,length)); failResize=false;
    assert(getCount-gets==returnCount-returns+1); // Only the failed grab had nothing to return.
    hasPsram=false; g_cameraReady=false;
    assert(cameraStreamFrame(buffer,capacity,length) && sensor.status.framesize==FRAMESIZE_CIF);
    hasPsram=true; g_cameraReady=false; assert(cameraInit());
    free(buffer);
    // Photos still work right after streaming, at their own resolution.
    fb=capturePhoto(FRAMESIZE_UXGA); assert(fb && fb->width==1600); esp_camera_fb_return(fb);
    assert(hostCameraMutex.depth==0 && hostCameraMutex.maxDepth>=2); // Nested entries use the recursive lock.
    std::cout<<"night camera: 128x gain, manual exposure bounds, locked live frames, stream-only quality and photo after stream passed\n";
}

static void testStreamLogic() {
    assert(streamEnabled());
    assert(streamTokenMatches(STREAM_TOKEN));
    assert(!streamTokenMatches("host-stream-key-0123456788") && !streamTokenMatches("host-stream-key"));
    assert(!streamTokenMatches("") && !streamTokenMatches(nullptr));
    const uint32_t local=(uint32_t)WiFi.localIP(), mask=(uint32_t)WiFi.subnetMask();
    assert(streamSameSubnet(0xc0a80202,local,mask) && !streamSameSubnet(0xc0a80301,local,mask));
    assert(!streamSameSubnet(0xc0a80202,local,0) && !streamSameSubnet(0,local,mask));
    char header[128];
    const size_t n=streamPartHeader(header,sizeof(header),1541);
    assert(std::string(header,n)=="--esp32camframe\r\nContent-Type: image/jpeg\r\nContent-Length: 1541\r\n\r\n");
    assert(streamPartHeader(header,10,1541)==0);
    assert(streamBaseUrl()=="http://192.168.2.50:81/");
    assert(streamViewerUrl()=="http://192.168.2.50:81/?key=host-stream-key-0123456789");
    const std::string page=streamPageHtml();
    assert(page.find(STREAM_TOKEN)==std::string::npos); // The key never sits in the page source.
    assert(page.find("/stream")!=std::string::npos && page.find("width=device-width")!=std::string::npos);
    assert(page.find("no-referrer")!=std::string::npos);
    assert(page.find("重新連線")!=std::string::npos && page.find("12000")!=std::string::npos); // reconnect button + watchdog
    assert(page.find("aspect-ratio:16/9")!=std::string::npos && page.find("object-fit:cover")!=std::string::npos);
    assert(!streamActive() && streamTryAcquire() && streamActive() && !streamTryAcquire());
    streamRelease(); assert(!streamActive());
    std::cout<<"stream logic: key check, same-subnet rule, multipart header, links, page and single viewer passed\n";
}

static void testNightControl() {
    preferencesData.clear(); state=SchedulerState{};
    assert(deviceControlInit(state));
    String error;
    assert(snapshot()["camera_mode"]=="day" && snapshot()["lights_forced_off"]==true);
    assert(snapshot()["stream_enabled"]==true && snapshot()["stream_url"]=="http://192.168.2.50:81/");
    assert(configure("camera","{\"brightness\":1,\"jpeg_quality\":10}",error));
    assert(configure("camera","{\"preset\":\"night\"}",error));
    CameraSettings now=cameraSettings();
    assert(now.exposureLevel==2 && now.gainCeiling==GAINCEILING_128X && now.manualExposure==0);
    assert(now.brightness==1 && now.jpegQuality==10); // Presets keep colour and JPEG choices.
    assert(snapshot()["camera_mode"]=="night" && snapshot()["automatic_exposure"]==true);
    for(const char* bad:{"{\"preset\":\"night\",\"brightness\":0}","{\"preset\":\"dusk\"}","{\"preset\":true}",
                         "{\"gain_ceiling\":7}","{\"manual_exposure\":1201}","{\"manual_exposure\":true}"}) {
        const auto before=preferencesData;
        assert(!configure("camera",bad,error));
        assert(preferencesData==before && cameraSettings().gainCeiling==GAINCEILING_128X);
    }
    assert(configure("camera","{\"manual_exposure\":600}",error));
    assert(snapshot()["automatic_exposure"]==false && snapshot()["manual_exposure"]==600);
    assert(snapshot()["camera_mode"]=="custom");
    state=SchedulerState{}; assert(cameraSetSettings(CameraSettings())); assert(deviceControlInit(state));
    assert(cameraSettings().manualExposure==600 && cameraSettings().gainCeiling==GAINCEILING_128X);
    JsonDocument stored; assert(!deserializeJson(stored,preferencesData.begin()->second.data(),preferencesData.begin()->second.size()));
    assert(stored["version"]==2 && stored["camera"].size()==7 && stored["camera"]["preset"].isNull());
    assert(configure("camera","{\"preset\":\"day\"}",error) && snapshot()["camera_mode"]=="day");
    assert(cameraSettings().gainCeiling==GAINCEILING_16X && cameraSettings().exposureLevel==1);
    // Boards upgraded from the original firmware keep their saved v1 settings.
    const std::string v1="{\"version\":1,\"camera\":{\"brightness\":-1,\"contrast\":0,\"saturation\":1,\"exposure_level\":0,\"gain_ceiling\":4,\"jpeg_quality\":9},"
        "\"monitor\":{\"monitor_enabled\":true,\"ai_enabled\":false,\"monitor_interval_sec\":40,\"ai_interval_sec\":12},"
        "\"detection\":{\"person_min_score\":0.6,\"person_score_margin\":0.1,\"alert_cooldown_sec\":5}}";
    preferencesData.begin()->second.assign(v1.begin(),v1.end());
    state=SchedulerState{}; assert(deviceControlInit(state));
    assert(cameraSettings().brightness==-1 && cameraSettings().gainCeiling==4 && cameraSettings().manualExposure==0);
    assert(state.monitorEnabled && state.monitorIntervalSec==40 && snapshot()["settings_persisted"]==true);
    for(const std::string& bad:{
        std::string("{\"version\":3,\"camera\":{},\"monitor\":{},\"detection\":{}}"),
        std::string(v1).replace(v1.find("\"version\":1"),11,"\"version\":2"),        // v2 needs 7 camera fields
        std::string(v1).replace(v1.find("\"jpeg_quality\":9"),16,"\"preset\":\"night\"")}) {
        preferencesData.begin()->second.assign(bad.begin(),bad.end());
        assert(!deviceControlInit(state) && snapshot()["settings_error"].as<std::string>().size()>0);
    }
    preferencesData.clear(); state=SchedulerState{}; assert(deviceControlInit(state));
    // While someone watches live, inference and scheduled alerts pause instead of fighting for the sensor.
    goodDetection();
    assert(streamTryAcquire());
    const int runs=inferenceCalls; const auto sends=telegramRequests.size();
    assert(!deviceDetect(error) && error.find("即時影片")!=std::string::npos && inferenceCalls==runs);
    deviceRunScheduledAI(); assert(inferenceCalls==runs && telegramRequests.size()==sends);
    assert(snapshot()["stream_active"]==true);
    streamRelease();
    assert(deviceDetect(error) && inferenceCalls==runs+1);
    std::cout<<"night control: presets, 128x gain, manual exposure, v1->v2 migration, invalid blobs and stream pause passed\n";
}

static void testNightInterfaces() {
    String error; state=SchedulerState{}; preferencesData.clear(); assert(deviceControlInit(state));
    WiFiClientSecure client; telegramInit(client);
    auto help=telegramCommand("/start");
    for(const char* command:{"/live","/night","/day","manual_exposure","128"}) assert(help.find(command)!=std::string::npos);
    telegramCommand("/night"); assert(cameraSettings().gainCeiling==GAINCEILING_128X && snapshot()["camera_mode"]=="night");
    const auto writes=preferencesWrites;
    assert(telegramCommand("/day now").find("不接受參數")!=std::string::npos && preferencesWrites==writes);
    assert(snapshot()["camera_mode"]=="night");
    auto status=telegramCommand("/status");
    assert(status.find("相機模式：夜間")!=std::string::npos && status.find("板載燈號強制關閉")!=std::string::npos);
    assert(status.find("即時影片：可用")!=std::string::npos && status.find(STREAM_TOKEN)==std::string::npos);
    telegramCommand("/day"); assert(snapshot()["camera_mode"]=="day");
    auto live=telegramCommand("/live",false);
    assert(live.find(streamViewerUrl())!=std::string::npos && live.find("同一個 WiFi")!=std::string::npos);
    assert(live.find("目前已有裝置")==std::string::npos);
    assert(streamTryAcquire());
    assert(telegramCommand("/live",false).find("目前已有裝置正在觀看")!=std::string::npos);
    assert(telegramCommand("/detect").find("即時影片觀看中")!=std::string::npos);
    assert(telegramCommand("/status",false).find("有人正在觀看")!=std::string::npos);
    streamRelease();
    assert(telegramCommand("/live extra",false).find("不接受參數")!=std::string::npos);
    delay(3000);
    auto night=payload(mcpExchange(call("camera_configure","{\"preset\":\"night\"}")));
    assert(night["result"]["structuredContent"]["camera_mode"]=="night");
    assert(night["result"]["structuredContent"]["gain_ceiling"]==6);
    assert(night["result"]["structuredContent"]["stream_url"]=="http://192.168.2.50:81/");
    delay(3000);
    assert(payload(mcpExchange(call("camera_configure","{\"preset\":\"day\",\"brightness\":1}")))["result"]["isError"]==true);
    delay(3000);
    auto manual=payload(mcpExchange(call("camera_configure","{\"manual_exposure\":900,\"gain_ceiling\":5}")));
    assert(manual["result"]["structuredContent"]["manual_exposure"]==900 && manual["result"]["structuredContent"]["automatic_exposure"]==false);
    auto tools=payload(mcpExchange("{\"jsonrpc\":\"2.0\",\"id\":2,\"method\":\"tools/list\"}"));
    assert(tools["result"]["tools"].size()==9);
    assert(tools["result"]["tools"][2]["inputSchema"]["properties"]["gain_ceiling"]["maximum"]==6);
    for(const auto& reply:telegramReplies) assert(reply.find("轥")==std::string::npos);
    std::cout<<"night interfaces: Telegram /night /day /live /status, MCP presets and manual exposure passed\n";
}

static void testHermesMode() {
    WiFi.sleepEnabled=true; streamPrepareWiFi(); assert(!WiFi.sleepEnabled);  // live view needs WiFi power save off
    String error; state=SchedulerState{}; preferencesData.clear(); assert(deviceControlInit(state));
    WiFiClientSecure client; telegramInit(client);
    assert(telegramCommandsEnabled() && snapshot()["telegram_commands"]==true);
    hostTelegramCommands=false;
    // A shared bot must never be polled here: Hermes would lose the message.
    telegramPending.push_back({CHAT_ID,"/photo"});
    const auto replies=telegramReplies.size();
    for(int i=0;i<3;++i) { delay(1100); assert(!handleTelegramMessages(state)); }
    assert(telegramPending.size()==1 && telegramReplies.size()==replies);
    telegramPending.clear();
    sendMessageTelegram("alert still goes out");
    assert(telegramReplies.size()==replies+1 && telegramReplies.back().find("alert still goes out")!=std::string::npos);
    const auto kbBefore=telegramKeyboards.size();
    sendMessageWithWebAppTelegram("boot plain", "開啟", "");
    assert(telegramKeyboards.size()==kbBefore); // Empty URL falls back to plain message.
    sendMessageWithWebAppTelegram("🟢 監視器已上線", "📹 開啟即時畫面", "https://example.ts.net:8443/?key=abc");
    assert(telegramKeyboards.size()==kbBefore+1 && telegramKeyboards.back().find("https://example.ts.net:8443/?key=abc")!=std::string::npos);
    assert(telegramReplies.back()=="🟢 監視器已上線"); // Keep boot notice clean without technical headers.
    assert(snapshot()["telegram_commands"]==false);
    delay(3000);
    // Hermes drives everything over MCP instead.
    auto link=payload(mcpExchange(call("live_view_link","{}")));
    assert(link["result"]["isError"].isNull());
    assert(link["result"]["structuredContent"]["url"]==streamViewerUrl());
    assert(link["result"]["structuredContent"]["viewer_active"]==false && link["result"]["structuredContent"]["same_wifi_only"]==true);
    assert(!link["result"]["structuredContent"]["device_id"].isNull());
    assert(payload(mcpExchange(call("live_view_link","{\"x\":1}")))["error"]["code"]==-32602);
    assert(streamTryAcquire());
    assert(payload(mcpExchange(call("live_view_link","{}")))["result"]["structuredContent"]["viewer_active"]==true);
    streamRelease();
    auto night=payload(mcpExchange(call("camera_configure","{\"preset\":\"night\"}")));
    assert(night["result"]["structuredContent"]["camera_mode"]=="night");
    auto tools=payload(mcpExchange("{\"jsonrpc\":\"2.0\",\"id\":3,\"method\":\"tools/list\"}"));
    assert(tools["result"]["tools"][8]["name"]=="live_view_link" && tools["result"]["tools"][8]["annotations"]["readOnlyHint"]==true);
    hostTelegramCommands=true;
    std::cout<<"Hermes mode: shared bot never polled, alerts still sent, live link and presets over MCP passed\n";
}

// Live-view size: switchable at runtime, saved apart from the settings blob, photos unaffected.
static void testStreamSize() {
    String error; state=SchedulerState{}; preferencesData.clear(); assert(deviceControlInit(state));
    assert(snapshot()["stream_size"]=="auto" && snapshot()["stream_size_active"]=="vga" && cameraStreamFrameSize()==FRAMESIZE_VGA);
    const auto settingsBlob=preferencesData;
    for(const char* bad:{"{\"stream_size\":\"uxga\"}","{\"stream_size\":1}","{\"stream_size\":\"hvga\",\"brightness\":1}",
                         "{\"stream_size\":null}"})
        assert(!configure("camera",bad,error));
    assert(cameraStreamFrameSize()==FRAMESIZE_VGA && preferencesData==settingsBlob);
    assert(configure("camera","{\"stream_size\":\"hvga\"}",error));
    assert(snapshot()["stream_size"]=="hvga");
    uint8_t* buffer=nullptr; size_t capacity=0,length=0;
    assert(cameraStreamFrame(buffer,capacity,length) && sensor.status.framesize==FRAMESIZE_HVGA);
    assert(capturePhoto(FRAMESIZE_HD)!=nullptr && sensor.status.framesize==FRAMESIZE_HD);   // photos keep full size
    esp_camera_fb_return(&frame);
    assert(cameraStreamFrame(buffer,capacity,length) && sensor.status.framesize==FRAMESIZE_HVGA);
    assert(configure("camera","{\"stream_size\":\"qvga\"}",error));
    assert(cameraStreamFrame(buffer,capacity,length) && sensor.status.framesize==FRAMESIZE_QVGA);
    // Survives reboot; the settings blob stays readable by older firmware.
    state=SchedulerState{}; cameraSetStreamFrameSize(FRAMESIZE_VGA); assert(deviceControlInit(state));
    assert(snapshot()["stream_size"]=="qvga" && !streamAutoSize());
    // Back to auto: saved, keeps the current size until speed says otherwise.
    assert(configure("camera","{\"stream_size\":\"auto\"}",error) && streamAutoSize());
    assert(snapshot()["stream_size"]=="auto" && snapshot()["stream_size_active"]=="qvga");
    state=SchedulerState{}; streamSetAutoSize(false); assert(deviceControlInit(state) && streamAutoSize());
    preferencesData["remote-monitor/stream_size"]={'b','a','d'};
    state=SchedulerState{}; assert(deviceControlInit(state) && snapshot()["stream_size"]=="auto");
    // MCP exposes the same switch and rejects anything else.
    delay(3000);
    auto changed=payload(mcpExchange(call("camera_configure","{\"stream_size\":\"hvga\"}")));
    assert(changed["result"]["structuredContent"]["stream_size"]=="hvga");
    delay(3000);
    assert(payload(mcpExchange(call("camera_configure","{\"stream_size\":\"svga\"}")))["error"]["code"]==-32602);
    free(buffer);
    preferencesData.clear(); state=SchedulerState{}; assert(deviceControlInit(state));
    std::cout<<"stream size: vga/hvga/qvga switch, saved separately, photos unaffected, MCP passed\n";
}

// Automatic size: shrink only after sustained slow frames, grow only when the bigger size
// would still be fast, never past the ends, and one late frame must not flip it.
static void testStreamAdapter() {
    assert(streamLevelSize(0)==FRAMESIZE_VGA && streamLevelSize(1)==FRAMESIZE_HVGA && streamLevelSize(2)==FRAMESIZE_QVGA);
    assert(streamLevelSize(-1)==FRAMESIZE_VGA && streamLevelSize(9)==FRAMESIZE_QVGA);
    assert(streamSizeLevel(FRAMESIZE_HVGA)==1 && streamSizeLevel(FRAMESIZE_UXGA)==0);
    StreamAdapter a; unsigned long t=1000; a.reset(0,t);
    // Fast link: stays VGA.
    for(int i=0;i<300;++i) assert(a.onFrame(40,t+=40)==0);
    // One late frame: no change.
    assert(a.onFrame(400,t+=400)==0);
    for(int i=0;i<20;++i) assert(a.onFrame(40,t+=40)==0);
    // Slow link: shrinks, but not before about 2 seconds of slowness.
    const unsigned long slowStart=t; int level=0;
    while(level==0) { level=a.onFrame(200,t+=200); assert(t-slowStart<4000); }
    assert(level==1 && t-slowStart>=kStreamShrinkAfterMs);
    // Still slow: next step, then it stops at the smallest size.
    for(int i=0;i<200;++i) level=a.onFrame(200,t+=200);
    assert(level==2 && a.level()==2);
    // Medium link at QVGA (~9 fps): not smooth enough to try a bigger size.
    for(int i=0;i<300;++i) assert(a.onFrame(110,t+=110)==2);
    // Good link: grows back one step at a time, only after about 6 seconds.
    const unsigned long fastStart=t; level=2;
    while(level==2) { level=a.onFrame(20,t+=20); assert(t-fastStart<10000); }
    assert(level==1 && t-fastStart>=kStreamGrowAfterMs);
    for(int i=0;i<1000;++i) level=a.onFrame(20,t+=20);
    assert(level==0);
    // Jittery slow link (mostly 200 ms, an occasional quick frame) must still shrink.
    a.reset(0,t); level=0;
    for(int i=0;i<200 && level==0;++i) level=a.onFrame(i%8==7?20:200,t+=(i%8==7?20:200));
    assert(level==1);
    a.reset(0,t);
    // Failed probes back off: link fine at QVGA (60 ms) but bigger sizes are slow (200 ms).
    // Each failed try doubles the wait (6 s, 12 s, 24 s ...), capped at 2 minutes.
    a.reset(2,t); std::vector<unsigned long> waits; unsigned long qvgaSince=t;
    for(int i=0;i<40000 && waits.size()<7;++i) {
        const int before=a.level();
        const unsigned long ms=before==2?60:200;
        const int after=a.onFrame(ms,t+=ms);
        if(before==2 && after==1) waits.push_back(t-qvgaSince);
        if(after==2 && before==1) qvgaSince=t;
    }
    assert(waits.size()==7);
    for(size_t i=0;i<waits.size();++i) {
        const unsigned long want=std::min<unsigned long>(kStreamGrowAfterMs<<i,kStreamMaxGrowWaitMs);
        assert(waits[i]>=want && waits[i]<want+1500);
    }
    // Good link everywhere: climbs QVGA -> HVGA -> VGA in about two grow steps.
    a.reset(2,t); const unsigned long climbAt=t;
    while(a.level()>0) { a.onFrame(40,t+=40); assert(t-climbAt<2*kStreamGrowAfterMs+1000); }
    // After failed probes the wait is long (48 s); once a probe succeeds it is back to normal,
    // so the next step up does not wait 48 s again.
    a.reset(2,t);
    for(int fails=0;fails<3;) { const int before=a.level(); const unsigned long ms=before==2?60:200;
        if(a.onFrame(ms,t+=ms)==2 && before==1) ++fails; }
    while(a.level()==2) a.onFrame(40,t+=40);   // link now good everywhere: HVGA probe succeeds
    const unsigned long hvgaAt=t;
    while(a.level()==1) { a.onFrame(40,t+=40); assert(t-hvgaAt<kStreamProbeWindowMs+2000); }
    assert(a.level()==0);
    // No flapping right at the thresholds: ~VGA 80 ms neither shrinks nor grows.
    for(int i=0;i<500;++i) assert(a.onFrame(80,t+=80)==0);
    std::cout<<"stream adapter: shrinks on sustained slowness, grows back, ignores one late frame, no flapping\n";
}

// 2026-12-26: a dark room with one strip of light, then a lit room with clothes on a rack, kept
// paging the owner with nobody there. Numbers below follow the real frames.
static void testFalseAlerts() {
    const auto pictured=[](auto pixel) {
        std::vector<uint8_t> image(96*96);
        for(int y=0;y<96;++y) for(int x=0;x<96;++x) image[y*96+x]=std::max(0,std::min(255,pixel(x,y)));
        return image;
    };
    const auto cellsOf=[](const std::vector<uint8_t>& image) {
        std::vector<uint8_t> cells(kSceneCells); sceneCells(image.data(),96,cells.data()); return cells;
    };
    const auto strip=[](int x,int y) { return y==48&&x>25&&x<45 ? 200 : x>25&&x<45&&y<60 ? 6+(x%3)*7 : 1+(x*7+y*3)%4; };
    const auto dark=pictured(strip);
    assert(sceneTooDark(dark.data(),dark.size()) && sceneTooDark(nullptr,0));
    const auto dim=pictured([](int x,int y) { return 4+(x+y)/4; });  // 0..47: dim, but shapes show
    assert(!sceneTooDark(dim.data(),dim.size()));
    const auto room=[](int x,int y) { return x<45&&y<50 ? 12+(x*5+y)%6 : 70+x/2+(x*3+y*5)%7; };
    const auto lit=pictured(room);
    assert(!sceneTooDark(lit.data(),lit.size()));

    // Exposure drift and noise are not a change; a person-sized shape is, even in similar tones.
    const auto usual=cellsOf(lit);
    for(int percent:{50,70,140}) {
        const auto view=cellsOf(pictured([&](int x,int y) { return room(x,y)*percent/100+(x*11+y*7)%5; }));
        assert(sceneChangedCells(view.data(),usual.data())==0);
    }
    const auto visitor=[&](int left) {
        return cellsOf(pictured([&](int x,int y) { return x>=left&&x<left+14&&y>=40&&y<80 ? 45 : room(x,y); }));
    };
    assert(sceneChangedCells(visitor(60).data(),usual.data())>=6);

    SceneMemory memory; assert(memory.empty());
    assert(!memory.observe(usual.data()) && !memory.empty());        // first view is the usual one
    const auto a=visitor(50),b=visitor(70);
    for(int i=0;i<10;++i) assert(memory.observe((i%2?a:b).data()));  // someone moving never becomes usual
    assert(memory.observe(a.data()) && !memory.observe(a.data()));  // a moved chair does, on its third look
    assert(!memory.changed(usual.data()) && !memory.observe(usual.data()) && !memory.changed(a.data()));
    for(int percent=100;percent<=160;percent+=4) {  // a sunny patch creeping up stays usual
        const auto day=cellsOf(pictured([&](int x,int y) { return x>48 ? room(x,y)*percent/100 : room(x,y); }));
        assert(!memory.observe(day.data()));
    }
    for(int left:{0,20,30,80}) { const auto view=visitor(left); for(int i=0;i<3;++i) memory.observe(view.data()); assert(!memory.changed(view.data())); }
    assert(memory.changed(a.data()));  // only the latest few are kept
    memory.clear(); assert(memory.empty() && memory.changed(usual.data()));

    preferencesData.clear(); state=SchedulerState{}; assert(deviceControlInit(state));
    String error; assert(configure("monitor","{\"ai_enabled\":true}",error));
    assert(configure("detection","{\"alert_cooldown_sec\":0}",error)); delay(60000);
    const auto sends=telegramRequests.size(); int runs=inferenceCalls;
    goodDetection(); personStep=-1;  // clothes: "person" every time, nothing moves
    for(int i=0;i<20;++i) deviceRunScheduledAI();
    assert(telegramRequests.size()==sends && inferenceCalls==runs+20);
    JsonDocument result; deviceDetectionStatus(result.to<JsonObject>());
    assert(result["person_detected"]==true && result["scene_changed"]==false && result["too_dark"]==false);
    assert(telegramCommand("/detect_status",false).find("不會發通知")!=std::string::npos);

    nextDetection=PersonDetectionResult{}; nextDetection.success=nextDetection.tooDark=true; runs=inferenceCalls;
    deviceRunScheduledAI(); assert(telegramRequests.size()==sends && inferenceCalls==runs+1);
    result.clear(); deviceDetectionStatus(result.to<JsonObject>());
    assert(result["success"]==true && result["too_dark"]==true && result["person_detected"].isNull() &&
           result["person_score"].isNull() && result["scene_changed"].isNull());
    assert(snapshot()["health"]["inference"]["success"]==true);
    const auto text=telegramCommand("/detect_status",false);
    assert(text.find("太暗")!=std::string::npos && text.find("沒有人")==std::string::npos);

    goodDetection(); deviceRunScheduledAI();  // somebody does walk in front of the clothes
    assert(telegramRequests.size()==sends+1);
    result.clear(); deviceDetectionStatus(result.to<JsonObject>()); assert(result["scene_changed"]==true);
    // Gone again before the second look: the clothes alone must not confirm it.
    emptyRoom(); deviceRunScheduledAI(); goodDetection();
    leavesAfterFirstLook=true; deviceRunScheduledAI(); leavesAfterFirstLook=false;
    assert(telegramRequests.size()==sends+1);
    // Switching detection on starts from the view of that moment.
    assert(configure("monitor","{\"ai_enabled\":false}",error)); deviceDetect(error);
    result.clear(); deviceDetectionStatus(result.to<JsonObject>()); assert(result["scene_changed"].isNull());
    goodDetection(); emptyRoom();
    std::cout<<"false alerts: dark room and unchanged view stay silent, a person moving in still alerts passed\n";
}

static void testUprightImages() {
    // Rotation helper: a 3x3 and a 4x4 picture against hand-written answers.
    const uint8_t three[9]={1,2,3,4,5,6,7,8,9};
    const std::map<int,std::vector<uint8_t>> turned={
        {0,{1,2,3,4,5,6,7,8,9}},{90,{7,4,1,8,5,2,9,6,3}},{180,{9,8,7,6,5,4,3,2,1}},{270,{3,6,9,2,5,8,1,4,7}}};
    for(const auto& item:turned) {
        uint8_t image[9]; memcpy(image,three,9); rotateSquareGray(image,3,item.first);
        assert(std::vector<uint8_t>(image,image+9)==item.second);
    }
    for(int degrees:{90,180,270}) {
        uint8_t image[16]; for(int i=0;i<16;++i) image[i]=i;
        rotateSquareGray(image,4,degrees);
        for(int y=0;y<4;++y) for(int x=0;x<4;++x) {
            const int dx=degrees==90?3-y:degrees==180?3-x:y, dy=degrees==90?x:degrees==180?3-y:3-x;
            assert(image[dy*4+dx]==y*4+x);
        }
    }
    // Dim frames are stretched, bright and featureless ones are left alone.
    std::vector<uint8_t> dim(96*96); for(size_t i=0;i<dim.size();++i) dim[i]=10+i%40;
    assert(stretchGray(dim.data(),dim.size(),8));
    assert(*std::max_element(dim.begin(),dim.end())>=215 && *std::min_element(dim.begin(),dim.end())<=16);
    std::vector<uint8_t> bright(96*96); for(size_t i=0;i<bright.size();++i) bright[i]=i%256;
    const auto brightBefore=bright; assert(!stretchGray(bright.data(),bright.size(),8) && bright==brightBefore);
    std::vector<uint8_t> flat(96*96,3); assert(!stretchGray(flat.data(),flat.size(),8) && flat[0]==3);
    std::vector<uint8_t> noise(96*96); for(size_t i=0;i<noise.size();++i) noise[i]=2+i%5;
    assert(stretchGray(noise.data(),noise.size(),8) && *std::max_element(noise.begin(),noise.end())<=40); // Gain is capped.

    preferencesData.clear(); state=SchedulerState{}; assert(deviceControlInit(state));
    String error;
    assert(snapshot()["rotate_cw"]==0);
    auto fb=capturePhoto(FRAMESIZE_VGA); assert(fb && fb->buf==jpegBytes && fb->width==640); cameraPhotoReturn(fb);
    for(const char* bad:{"{\"rotate_cw\":45}","{\"rotate_cw\":360}","{\"rotate_cw\":-90}","{\"rotate_cw\":true}",
                         "{\"rotate_cw\":\"270\"}","{\"rotate_cw\":270,\"brightness\":1}"})
        assert(!configure("camera",bad,error) && snapshot()["rotate_cw"]==0);
    preferencesFailSave=true;
    assert(!configure("camera","{\"rotate_cw\":270}",error) && snapshot()["rotate_cw"]==0);
    preferencesFailSave=false;

    // Every pixel of a real-size photo lands where the turned picture needs it, in BGR for the encoder.
    for(int degrees:{90,180,270}) for(framesize_t size:{FRAMESIZE_VGA,FRAMESIZE_HD}) {
        assert(configure("camera","{\"rotate_cw\":"+std::to_string(degrees)+"}",error));
        const int held=getCount-returnCount;
        fb=capturePhoto(size); assert(fb);
        const size_t w=mockJpegWidth, h=mockJpegHeight;
        assert(getCount-returnCount==held); // The driver buffer is already back while we send the copy.
        assert(fb->width==(degrees==180?w:h) && fb->height==(degrees==180?h:w) && fb->format==PIXFORMAT_JPEG);
        assert(encodedWidth==fb->width && encodedHeight==fb->height && cameraJpegLooksComplete(fb->buf,fb->len));
        for(size_t y=0;y<h;++y) for(size_t x=0;x<w;++x) {
            const size_t dx=degrees==90?h-1-y:degrees==180?w-1-x:y, dy=degrees==90?x:degrees==180?h-1-y:w-1-x;
            const auto rgb=mockJpegPixel(x,y); const uint8_t* out=&encodedPixels[(dy*encodedWidth+dx)*3];
            assert(out[0]==rgb[2] && out[1]==rgb[1] && out[2]==rgb[0]);
        }
        cameraPhotoReturn(fb);
        assert(getCount-returnCount==held);
    }
    fb=capturePhoto(FRAMESIZE_UXGA); assert(fb && fb->width==768 && fb->height==1024); cameraPhotoReturn(fb);
    // Rotation trouble must never cost the owner the photo itself.
    for(bool* failure:{&failFullDecode,&failJpegEncode}) {
        *failure=true; fb=capturePhoto(FRAMESIZE_VGA); assert(fb && fb->buf==jpegBytes && fb->width==640);
        cameraPhotoReturn(fb); *failure=false;
    }
    assert(getCount==returnCount+failedGetCount);
    // The model sees the same upright view.
    uint8_t gray[96*96]; assert(captureGray96(gray,sizeof(gray)));
    assert(gray[95*96+0]==pixels[0] && gray[0]==pixels[95] && gray[95*96+95]==pixels[95*96]);
    // Saved across reboot; damaged values fall back to the configured default.
    state=SchedulerState{}; assert(deviceControlInit(state) && snapshot()["rotate_cw"]==270);
    preferencesData["remote-monitor/rotate_cw"]={'4','5'};
    state=SchedulerState{}; assert(deviceControlInit(state) && snapshot()["rotate_cw"]==0);
    // Alerts, manual Telegram photos and MCP images all carry the upright copy.
    delay(3000);
    assert(payload(mcpExchange(call("camera_configure","{\"rotate_cw\":270}")))["result"]["structuredContent"]["rotate_cw"]==270);
    delay(3000);
    assert(payload(mcpExchange(call("camera_configure","{\"rotate_cw\":45}")))["result"]["isError"]==true);
    assert(payload(mcpExchange(call("camera_configure","{\"rotate_cw\":271}")))["error"]["code"]==-32602);
    delay(3000);
    const std::string upright=payload(mcpExchange(call("camera_capture","{\"resolution\":\"vga\"}")))["result"]["content"][0]["data"];
    assert(upright=="/9hVUCH/2Q==");
    const std::string uprightJpeg("\xFF\xD8UP!\xFF\xD9",7);
    assert(deviceSendPhoto(FRAMESIZE_VGA,"manual",error) && telegramRequests.back().find(uprightJpeg)!=std::string::npos);

    // One stray hit is checked again and stays silent; two in a row alert with the upright photo.
    emptyRoom(); deviceRunScheduledAI();
    goodDetection(); onlyFirstHits=1;
    auto sends=telegramRequests.size(); int runs=inferenceCalls;
    deviceRunScheduledAI();
    assert(telegramRequests.size()==sends && inferenceCalls==runs+2);
    onlyFirstHits=0; goodDetection(); runs=inferenceCalls;
    deviceRunScheduledAI();
    assert(telegramRequests.size()==sends+1 && inferenceCalls==runs+2);
    assert(telegramRequests.back().find(uprightJpeg)!=std::string::npos);
    emptyRoom(); runs=inferenceCalls;
    deviceRunScheduledAI(); assert(inferenceCalls==runs+1); // Empty rooms cost no extra inference.
    goodDetection();
    assert(configure("camera","{\"rotate_cw\":0}",error));
    std::cout<<"upright images: rotation of photos and model input, dim-frame stretch, fallback and two-frame alert confirmation passed\n";
}

static void testWeakLinkUpload() {
    setupSensor(); WiFi.sleepEnabled=true;
    String error;
    auto send=[&] { return deviceSendPhoto(FRAMESIZE_VGA,"weak",error); };
    // Slow but moving: longer than 10 s in total still arrives, on one connection, with Wi-Fi awake.
    telegramWriteLimit=100; telegramWriteMs=1000; telegramConnects=0; telegramSentAsleep=false;
    auto before=millis();
    assert(send() && millis()-before>10000 && telegramConnects==1);
    assert(!telegramSentAsleep && WiFi.sleepEnabled); // Back to modem sleep afterwards.
    // Stalled: give up after 10 s without progress, try once more, then report failure.
    telegramWriteLimit=0; telegramWriteMs=500; telegramConnects=0; before=millis();
    assert(!send() && telegramConnects==2 && millis()-before<60000);
    // An unreachable server is tried twice; a refused photo is not sent again.
    telegramWriteLimit=1024; telegramWriteMs=0; telegramConnectSuccess=false; telegramConnects=0;
    assert(!send() && telegramConnects==2);
    telegramConnectSuccess=true; telegramConnects=0;
    const String ok=telegramHttpResponse; telegramHttpResponse="HTTP/1.1 400 Bad Request\r\n\r\n{\"ok\":false}";
    assert(!send() && telegramConnects==1);
    telegramHttpResponse=ok; assert(send());
    std::cout<<"weak link: slow uploads finish, stalls retry once, refusals do not, Wi-Fi awake while sending passed\n";
}

static void testCoolingAndRF() {
    // Active streaming disables modem sleep; idle re-enables modem sleep to keep ESP32 cool.
    streamPrepareWiFi(); assert(!WiFi.sleepEnabled);
    streamIdleWiFi(); assert(WiFi.sleepEnabled);
    // Camera uses 16 MHz XCLK (avoids 20 MHz 2.4GHz channel 1/6/11 harmonics) and powers down after idle.
    setupSensor(); g_cameraReady=false; assert(cameraInit());
    assert(config.xclk_freq_hz==16000000);
    assert(cameraIsAwake());
    assert(!cameraCheckIdle(10000));
    delay(10000);
    assert(cameraCheckIdle(10000));
    assert(!cameraIsAwake());
    assert(pinLevels[PWDN_GPIO_NUM]==HIGH);
    // A sensor that stopped answering stays unpowered until the next attempt, then comes back.
    failInits=2; assert(!cameraInit());
    assert(pinLevels[PWDN_GPIO_NUM]==HIGH && !cameraIsAwake());
    // One silent start is retried on the spot after seconds without power, so no photo is lost.
    failInits=1; auto before=millis(); int starts=initCount;
    assert(cameraInit() && initCount==starts+2 && millis()-before>=3000);
    assert(pinLevels[PWDN_GPIO_NUM]==LOW && cameraIsAwake());
    cameraSleep();
    // Next live frame transparently wakes the sensor back up.
    uint8_t* buf=nullptr; size_t cap=0, len=0;
    assert(cameraStreamFrame(buf,cap,len));
    assert(cameraIsAwake());
    free(buf);
    std::cout<<"cooling & RF: 16MHz XCLK, idle sensor power-down, power-cycle and retry of a silent sensor, transparent wake and WiFi idle sleep passed\n";
}

int main(int argc,char** argv) {
    testLightsOff();
    setupSensor();
    if(argc>1 && std::string(argv[1])=="--bridge") {
        cameraInit(); assert(deviceControlInit(state)); goodDetection(); mcpInit();
        std::string line;
        while(std::getline(std::cin,line)) {
            delay(3000);
            JsonDocument input,output;
            if(deserializeJson(input,line)) return 1;
            auto socket=std::make_shared<SocketMock>();
            socket->input=input["request"].as<std::string>();
            pendingSocket=socket;
            assert(handleMcpClient(state));
            output["response"]=socket->output;
            std::string encoded; serializeJson(output,encoded);
            std::cout<<encoded<<std::endl;
        }
        return 0;
    }
    testIdentity(); testCamera(); testSharedControl(); testMcp(); testTelegram();
    testNightCamera(); testStreamLogic(); testNightControl(); testNightInterfaces(); testHermesMode(); testStreamSize(); testStreamAdapter(); testUprightImages(); testFalseAlerts(); testWeakLinkUpload(); testCoolingAndRF();
    if(const char* path=getenv("DUMP_TELEGRAM")) {
        // Lets a reviewer render the real replies at phone width.
        if(FILE* out=fopen(path,"wb")) {
            for(const auto& reply:telegramReplies) { fputs(reply.c_str(),out); fputs("\n\x1e\n",out); }
            fputs(String(streamPageHtml()).c_str(),out);
            fclose(out);
        }
    }
    std::cout<<"All firmware host checks passed\n";
}
