// Wi-Fi without reflashing.
// Boot: try the network saved from the setup page, then the one in secrets.h, WIFI_TRY_MS each.
// If neither connects: open the hotspot "Rover-Setup" with a captive portal (http://192.168.4.1) that asks for a
// new name and password, saves them in EEPROM and reboots. With nobody connected for PORTAL_IDLE_MS it reboots and
// tries the known networks again. Runs inside setup(), before MQTT: nothing can drive the motors meanwhile.
#pragma once
#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>
#include <DNSServer.h>
#include <EEPROM.h>

#ifndef SETUP_AP_PASS
#define SETUP_AP_PASS "rover1234"          // hotspot password, 8+ characters; override in secrets.h
#endif
static_assert(sizeof(SETUP_AP_PASS) >= 9, "SETUP_AP_PASS needs at least 8 characters");

const unsigned long WIFI_TRY_MS = 20000;       // per known network
const unsigned long PORTAL_IDLE_MS = 180000;
const int EEPROM_BYTES = 128;                  // bytes 0-4: wheel wiring (main.cpp)
const int CRED_AT = 16;                        // magic, ssid[33], pass[65]
const uint8_t CRED_MAGIC = 0x5A;

struct WifiCred {
    char ssid[33];
    char pass[65];
};
WifiCred wifiCred;                             // the network in use

bool loadCred(WifiCred& c) {
    if (EEPROM.read(CRED_AT) != CRED_MAGIC) {
        return false;
    }
    EEPROM.get(CRED_AT + 1, c);
    c.ssid[32] = 0;
    c.pass[64] = 0;
    return c.ssid[0] != 0;
}

bool saveCred(const WifiCred& c) {
    EEPROM.write(CRED_AT, CRED_MAGIC);
    EEPROM.put(CRED_AT + 1, c);
    return EEPROM.commit();
}

void makeCred(WifiCred& c, const char* ssid, const char* pass) {
    memset(&c, 0, sizeof(c));
    strncpy(c.ssid, ssid, sizeof(c.ssid) - 1);
    strncpy(c.pass, pass, sizeof(c.pass) - 1);
}

bool tryNetwork(const WifiCred& c, Print& log) {
    log.printf("Wi-Fi: trying '%s'...\n", c.ssid);
    WiFi.begin(c.ssid, c.pass);
    unsigned long start = millis();
    while (millis() - start < WIFI_TRY_MS) {
        if (WiFi.status() == WL_CONNECTED) {
            return true;
        }
        delay(100);
    }
    WiFi.disconnect();
    return false;
}

String htmlEscape(const String& s) {
    String o;
    for (unsigned int i = 0; i < s.length(); i++) {
        char ch = s[i];
        if (ch == '&') o += F("&amp;");
        else if (ch == '<') o += F("&lt;");
        else if (ch == '>') o += F("&gt;");
        else if (ch == '"') o += F("&quot;");
        else o += ch;
    }
    return o;
}

void runSetupPortal(Print& log) {
    ESP8266WebServer web(80);
    DNSServer dns;
    const IPAddress ip(192, 168, 4, 1);

    String options;
    WiFi.mode(WIFI_STA);
    int found = WiFi.scanNetworks();
    for (int i = 0; i < found && i < 20; i++) {
        options += "<option value=\"" + htmlEscape(WiFi.SSID(i)) + "\">";
    }
    WiFi.scanDelete();

    WiFi.mode(WIFI_AP);
    WiFi.softAPConfig(ip, ip, IPAddress(255, 255, 255, 0));
    WiFi.softAP("Rover-Setup", SETUP_AP_PASS);
    dns.start(53, "*", ip);                    // every name resolves to us: phones show "sign in to network"

    const String head = F("<!DOCTYPE html><meta charset=utf-8><meta name=viewport content='width=device-width'>"
                          "<style>body{font:18px sans-serif;margin:24px}input,button{font:inherit;width:100%;"
                          "box-sizing:border-box;padding:10px;margin:6px 0 16px}</style>");
    bool rebootNow = false;

    web.on("/", HTTP_GET, [&]() {
        web.send(200, "text/html", head +
                 F("<h2>Rover Wi-Fi setup</h2><form method=post action=/save>Network name (2.4 GHz)"
                   "<input name=ssid list=nets maxlength=32 required autocapitalize=none><datalist id=nets>") +
                 options +
                 F("</datalist>Password<input name=pass type=password maxlength=64><button>Save</button></form>"));
    });
    web.on("/save", HTTP_POST, [&]() {
        String ssid = web.arg("ssid"), pass = web.arg("pass");
        if (ssid.length() == 0 || ssid.length() > 32 || pass.length() > 64) {
            web.send(400, "text/html", head + F("Bad name or password length. <a href=/>Back</a>"));
            return;
        }
        WifiCred c;
        makeCred(c, ssid.c_str(), pass.c_str());
        if (!saveCred(c)) {
            web.send(500, "text/html", head + F("Could not save. <a href=/>Back</a>"));
            return;
        }
        web.send(200, "text/html", head + F("Saved. The rover restarts and connects. If <b>Rover-Setup</b> "
                                            "shows up again after a minute, the name or password was wrong."));
        rebootNow = true;
    });
    web.onNotFound([&]() {                     // the phone's connectivity checks land here
        web.sendHeader("Location", "http://192.168.4.1/", true);
        web.send(302, "text/plain", "");
    });
    web.begin();
    log.println("Setup hotspot 'Rover-Setup' open, page at http://192.168.4.1");

    unsigned long lastClient = millis();
    while (true) {
        dns.processNextRequest();
        web.handleClient();
        if (WiFi.softAPgetStationNum() > 0) {
            lastClient = millis();
        }
        if (rebootNow || millis() - lastClient > PORTAL_IDLE_MS) {
            delay(1500);                       // let the reply reach the phone
            ESP.restart();
        }
        delay(2);
    }
}

// Call once from setup(). Returns only when connected (otherwise the portal reboots the board).
void wifiConnectOrPortal(const char* defaultSsid, const char* defaultPass, Print& log) {
    WiFi.persistent(false);                    // credentials are kept by us, not rewritten by the SDK
    WiFi.mode(WIFI_STA);
    if (loadCred(wifiCred) && tryNetwork(wifiCred, log)) {
        return;
    }
    makeCred(wifiCred, defaultSsid, defaultPass);
    if (tryNetwork(wifiCred, log)) {
        return;
    }
    runSetupPortal(log);
}
