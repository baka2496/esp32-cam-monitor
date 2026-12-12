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
#define BOT_TOKEN "host-test-bot-token"
#define CHAT_ID "host-test-chat"
#define MCP_AUTH_TOKEN "host-test-token-not-a-secret-123456"
#define DEVICE_NAME ""
#define STREAM_TOKEN "host-stream-key-0123456789"
// Runtime switch so one binary can test both normal and Hermes send-only modes.
static bool hostTelegramCommands=true;
#undef TELEGRAM_COMMANDS
#define TELEGRAM_COMMANDS hostTelegramCommands
#include "../../src/device_identity.cpp"
#include "../../src/camera.cpp"
#include "../../src/device_control.cpp"
#include "../../src/telegram.cpp"
#include "../../src/mcp_server.cpp"
#include "../../src/scheduler.cpp"
#include "../../src/stream_logic.cpp"
#include "../../src/motion.cpp"

static PersonDetectionResult nextDetection;
static float calledMinimum=0,calledMargin=0;
static int inferenceCalls=0;
PersonDetectionResult runPersonDetection(float minimum,float margin) {
    ++inferenceCalls; calledMinimum=minimum; calledMargin=margin;
    delay(nextDetection.durationMs); return nextDetection;
}

static sensor_t sensor;
static camera_config_t config;
static int initCount=0, resizeCount=0, getCount=0, returnCount=0;
static int failedGetCount=0;
static bool failRegister=false, failCapture=false, badFormat=false, failResize=false;
static std::map<std::string,int> registers;
static uint8_t pixels[96*96];
static camera_fb_t frame;
sensor_t* esp_camera_sensor_get() { return &sensor; }
esp_err_t esp_camera_init(const camera_config_t* c) {
    if(failCameraInitWith) return failCameraInitWith;
    config=*c; ++initCount; sensor.status.framesize=c->frame_size; return ESP_OK;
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
        else if(sensor.status.framesize==FRAMESIZE_CIF) { width=400; height=296; }
        else { width=800; height=600; }
    }
    frame={pixels,gray?sizeof(pixels):size_t(1541),width,height,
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
    assert(telegramRequests.back().find(std::string(reinterpret_cast<char*>(pixels),1541))!=std::string::npos);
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
    deviceRunScheduledAI();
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
    assert(encoded.size()==((1541+2)/3)*4 && encoded.substr(0,8)=="AAECAwQF" && encoded.back()=='=');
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
    assert(length==1541 && capacity==1541 && !memcmp(buffer,pixels,length));
    assert(registers["quality"]==kStreamJpegQuality && kStreamJpegQuality>cameraSettings().jpegQuality);
    uint8_t* firstBuffer=buffer;
    assert(cameraStreamFrame(buffer,capacity,length) && buffer==firstBuffer && capacity==1541);
    assert(hostCameraMutex.takes>takesBefore && hostCameraMutex.depth==0); // Locked and released.
    failCapture=true; assert(!cameraStreamFrame(buffer,capacity,length)); failCapture=false;
    badFormat=true; assert(!cameraStreamFrame(buffer,capacity,length)); badFormat=false;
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
    assert(stored["version"]==3 && stored["camera"].size()==7 && stored["camera"]["preset"].isNull());
    assert(stored["monitor"].size()==8 && stored["monitor"]["motion_enabled"]==false);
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

// A 100x56 luma frame (800x448 at 1/8). blobX>=0 draws a bright 20x32 "person".
static std::vector<uint8_t> motionFrame(int blobX,int noise=0,int shift=0) {
    std::vector<uint8_t> frame(100*56);
    for(int y=0;y<56;++y) for(int x=0;x<100;++x) {
        int value=80+(x%20)+shift+(((x*7+y*13)%3)?noise:-noise);
        if(blobX>=0 && x>=blobX && x<blobX+20 && y>=12 && y<44) value=210;
        frame[y*100+x]=(uint8_t)std::max(0,std::min(255,value));
    }
    return frame;
}

static MotionGrid motionGrid(const std::vector<uint8_t>& frame) {
    MotionGrid grid; motionGridFromLuma(frame.data(),100,56,grid); assert(grid.valid); return grid;
}

static void testMotion() {
    // Detector: noise, lighting and exposure shifts are not motion; a walking blob is.
    const auto still=motionFrame(-1), left=motionFrame(20), right=motionFrame(60);
    MotionDetector detector; unsigned long t=1000;
    assert(!detector.update(motionGrid(still),2,t).candidate && detector.hasReference());
    t+=1000; assert(!detector.update(motionGrid(still),2,t).candidate);
    t+=1000; assert(!detector.update(motionGrid(motionFrame(-1,6)),2,t).candidate);      // sensor noise
    t+=1000; assert(!detector.update(motionGrid(motionFrame(-1,0,50)),2,t).candidate);   // lights / auto exposure
    detector.reset(); t+=1000; detector.update(motionGrid(still),2,t);
    t+=1000; auto first=detector.update(motionGrid(left),2,t);
    assert(first.candidate && !first.triggered && first.changedPct>=2);
    t+=1000; auto second=detector.update(motionGrid(right),2,t);
    assert(second.candidate && second.triggered);                                      // two checks in a row
    t+=1000; assert(!detector.update(motionGrid(right),2,t).triggered);                // stopped moving
    // Auto exposure brightening the whole frame while someone walks: still motion.
    detector.reset(); t+=1000; detector.update(motionGrid(still),2,t);
    std::vector<uint8_t> brighterWalk=motionFrame(-1,0,20);
    for(int y=12;y<44;++y) for(int x=40;x<60;++x) brighterWalk[y*100+x]=230;
    t+=1000; auto exposed=detector.update(motionGrid(brighterWalk),2,t);
    assert(exposed.candidate && exposed.changedPct<=kMotionMaxAreaPct);
    detector.reset(); t+=1000; detector.update(motionGrid(still),50,t);
    t+=1000; assert(!detector.update(motionGrid(left),50,t).candidate);                // below area threshold
    detector.reset(); t+=1000; detector.update(motionGrid(still),2,t);
    t+=kMotionGapResetMs+1000; assert(!detector.update(motionGrid(left),2,t).candidate); // stale reference dropped
    std::vector<uint8_t> scrambled(still);
    for(int y=0;y<56;++y) for(int x=0;x<100;++x) {
        const int band=(x*kMotionCols/100)%5;
        scrambled[y*100+x]=(uint8_t)(band<2?200:band<4?0:still[y*100+x]);
    }
    detector.reset(); t+=1000; detector.update(motionGrid(still),2,t);
    t+=1000; auto whole=detector.update(motionGrid(scrambled),2,t);
    assert(whole.changedPct>kMotionMaxAreaPct && !whole.candidate);                    // whole frame = not a person
    // JPEG path decodes at 1/8 into the same grid; decode failure is reported.
    jpegLumaWidth=100; jpegLumaHeight=56; jpegLumaFrames={left}; jpegSampleIndex=0;
    uint8_t jpeg[16]={0xff,0xd8,1,2,3,4,5,6,7,8,9,10,11,12,0xff,0xd9};
    MotionGrid decoded; assert(motionGridFromJpeg(jpeg,sizeof(jpeg),decoded));
    assert(!memcmp(decoded.luma,motionGrid(left).luma,kMotionCells));
    failJpegDecode=true; assert(!motionGridFromJpeg(jpeg,sizeof(jpeg),decoded)); failJpegDecode=false;

    // Settings: validated, saved (v3) and restored; scheduled AI pauses while motion is on.
    String error; state=SchedulerState{}; preferencesData.clear(); assert(deviceControlInit(state));
    WiFiClientSecure client; telegramInit(client);
    assert(!deviceMotionLoop() && snapshot()["motion_enabled"]==false);
    for(const char* bad:{"{\"motion_area_pct\":0}","{\"motion_area_pct\":51}","{\"motion_area_pct\":true}",
                         "{\"motion_cooldown_sec\":-1}","{\"motion_require_person\":\"yes\"}","{\"motion_enabled\":1}"})
        assert(!configure("monitor",bad,error));
    assert(configure("monitor","{\"motion_enabled\":true,\"ai_enabled\":true}",error));
    auto status=snapshot();
    assert(status["motion_enabled"]==true && status["ai_paused_by_motion"]==true);
    assert(status["motion_area_pct"]==2 && status["motion_cooldown_sec"]==30 && status["motion_require_person"]==false);
    state=SchedulerState{}; assert(deviceControlInit(state) && snapshot()["motion_enabled"]==true);

    // A failed grab backs off 30 s instead of re-initialising the camera every second
    // (five failed inits in a row reboot the board).
    failCapture=true; const int failedGets=failedGetCount;
    assert(deviceMotionLoop() && failedGetCount>failedGets);
    const int afterFail=failedGetCount;
    for(int i=0;i<25;++i) { delay(1000); assert(!deviceMotionLoop()); }
    assert(failedGetCount==afterFail && snapshot()["health"]["motion"]["success"]==false);
    failCapture=false;
    // Camera vanished from its bus (0x105): never reboot (a soft restart cannot bring it back),
    // report it, and probe only every 30 s; recovers once the sensor answers again.
    { CameraLock lock; esp_camera_deinit(); g_cameraReady=false; }
    failCameraInitWith=ESP_ERR_NOT_FOUND; const int restarts=ESP.restarts;
    for(int i=0;i<8;++i) { delay(30000); deviceMotionLoop(); }
    assert(ESP.restarts==restarts && cameraMissing());
    failCameraInitWith=0; delay(24000);
    delay(6000); jpegLumaFrames={still}; jpegSampleIndex=0;
    assert(deviceMotionLoop() && jpegSampleIndex==1 && !cameraMissing());
    delay(1000);
    // Nobody watching: sample ~1/s, alert on the second moving check, then cool down.
    jpegLumaFrames={still,still,left,right,left,right,right,left,right}; jpegSampleIndex=0;
    const auto sends=telegramRequests.size();
    assert(deviceMotionLoop());                          // reference
    assert(!deviceMotionLoop() && jpegSampleIndex==1);   // rate limited
    delay(1000); assert(deviceMotionLoop());             // still
    delay(1000); deviceMotionLoop();                     // moving once
    assert(telegramRequests.size()==sends);
    delay(1000); deviceMotionLoop();                     // moving twice -> photo
    assert(telegramRequests.size()==sends+1);
    assert(telegramRequests.back().find("sendPhoto")!=std::string::npos);
    assert(telegramRequests.back().find("偵測到畫面有人")!=std::string::npos);
    status=snapshot();
    assert(status["motion_events"]==1 && status["motion_cooldown_remaining_sec"].as<int>()>0);
    assert(status["health"]["motion"]["success"]==true);
    delay(1000); deviceMotionLoop(); delay(1000); deviceMotionLoop();
    assert(telegramRequests.size()==sends+1);           // cooling down
    delay(30000); deviceMotionLoop();                    // new reference after the gap
    delay(1000); deviceMotionLoop(); delay(1000); deviceMotionLoop();
    assert(telegramRequests.size()==sends+2);
    // A failed send retries after 30 s instead of the full cooldown.
    telegramConnectSuccess=false;
    assert(configure("monitor","{\"motion_cooldown_sec\":0}",error));
    jpegLumaFrames={still,left,right}; jpegSampleIndex=0;
    delay(5000); deviceMotionLoop(); delay(1000); deviceMotionLoop(); delay(1000); deviceMotionLoop();
    assert(snapshot()["health"]["motion"]["success"]==false && snapshot()["motion_cooldown_remaining_sec"]==0);
    telegramConnectSuccess=true;

    // Live view: the stream task queues the frame, the loop sends it, nothing samples twice.
    jpegLumaFrames={still,left,right}; jpegSampleIndex=0;
    delay(31000);
    assert(streamTryAcquire());
    const auto beforeStream=telegramRequests.size();
    deviceMotionStreamFrame(jpeg,sizeof(jpeg));
    delay(1000); deviceMotionStreamFrame(jpeg,sizeof(jpeg));
    deviceMotionStreamFrame(jpeg,sizeof(jpeg)); assert(jpegSampleIndex==2);      // rate limited
    delay(1000); deviceMotionStreamFrame(jpeg,sizeof(jpeg));
    assert(telegramRequests.size()==beforeStream);                              // stream task never sends
    assert(deviceMotionLoop() && telegramRequests.size()==beforeStream+1);
    assert(telegramRequests.back().find(std::string((const char*)jpeg+2,4))!=std::string::npos);
    assert(!deviceMotionLoop() && jpegSampleIndex==3);                          // loop does not grab while streaming
    // Cooldown also holds back live-view alerts.
    assert(configure("monitor","{\"motion_cooldown_sec\":60}",error));
    jpegLumaFrames={still,left,right}; jpegSampleIndex=0;
    delay(5000); deviceMotionStreamFrame(jpeg,sizeof(jpeg));
    delay(1000); deviceMotionStreamFrame(jpeg,sizeof(jpeg));
    delay(1000); deviceMotionStreamFrame(jpeg,sizeof(jpeg));
    assert(jpegSampleIndex==3 && !deviceMotionLoop() && telegramRequests.size()==beforeStream+1);
    assert(configure("monitor","{\"motion_cooldown_sec\":0}",error));
    delay(1000);
    streamRelease();

    // Optional person check: motion without a person stays quiet.
    assert(configure("monitor","{\"motion_require_person\":true}",error));
    nextDetection=PersonDetectionResult(); nextDetection.success=true; nextDetection.personScore=0.1f; nextDetection.noPersonScore=0.9f;
    jpegLumaFrames={still,left,right}; jpegSampleIndex=0;
    const auto beforePerson=telegramRequests.size(); const int runs=inferenceCalls;
    delay(5000); deviceMotionLoop(); delay(1000); deviceMotionLoop(); delay(1000); deviceMotionLoop();
    assert(inferenceCalls==runs+1 && telegramRequests.size()==beforePerson);
    goodDetection(); jpegLumaFrames={still,left,right}; jpegSampleIndex=0;
    delay(1000); deviceMotionLoop(); delay(1000); deviceMotionLoop(); delay(1000); deviceMotionLoop();
    assert(telegramRequests.size()==beforePerson+1 && telegramRequests.back().find("已確認是人")!=std::string::npos);

    // Telegram and MCP expose the same switches.
    assert(telegramCommand("/start").find("/motion_on")!=std::string::npos);
    telegramCommand("/motion_off"); assert(snapshot()["motion_enabled"]==false);
    assert(telegramCommand("/motion_on now").find("不接受參數")!=std::string::npos && snapshot()["motion_enabled"]==false);
    telegramCommand("/motion_on"); assert(snapshot()["motion_enabled"]==true);
    assert(telegramCommand("/status").find("有人走動通知：開啟")!=std::string::npos);
    delay(3000);
    auto tools=payload(mcpExchange("{\"jsonrpc\":\"2.0\",\"id\":9,\"method\":\"tools/list\"}"));
    assert(tools["result"]["tools"][3]["inputSchema"]["properties"]["motion_area_pct"]["maximum"]==50);
    auto changed=payload(mcpExchange(call("monitor_configure","{\"motion_area_pct\":5}")));
    assert(changed["result"]["structuredContent"]["motion_area_pct"]==5);
    delay(3000);
    assert(payload(mcpExchange(call("monitor_configure","{\"motion_area_pct\":51}")))["error"]["code"]==-32602);
    jpegLumaFrames.clear(); jpegSampleIndex=0;
    preferencesData.clear(); state=SchedulerState{}; assert(deviceControlInit(state));
    std::cout<<"motion: noise/lighting ignored, walking detected in 2 checks, cooldown, retry, live view handoff, person check, Telegram/MCP switches passed\n";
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
    testNightCamera(); testStreamLogic(); testNightControl(); testNightInterfaces(); testHermesMode(); testMotion();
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
