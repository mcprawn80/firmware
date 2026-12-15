#include "UptimeClock.h"
#include "configuration.h"
#if HAS_WIFI
#include "NodeDB.h"
#include "concurrency/Periodic.h"
#include "gps/RTC.h"
#include "mesh/wifi/WiFiAPClient.h"

#include "main.h"
#include "mesh/api/WiFiServerAPI.h"
#include "target_specific.h"
#include <WiFi.h>

#if HAS_ETHERNET && defined(ARCH_ESP32)
#include <ETH.h>
#include <SPI.h>
#endif // HAS_ETHERNET

#if HAS_ETHERNET && defined(ETH_SHARED_SPI)
#include "platform/esp32/SharedBusEthernet.h"
#endif

#if HAS_ETHERNET && defined(USE_CH390D)
#include "ESP32_CH390.h"
#include "hal/spi_types.h"
#define ETH CH390
#endif // HAS_ETHERNET

#include <WiFiUdp.h>
#ifdef ARCH_ESP32
#if !MESHTASTIC_EXCLUDE_WEBSERVER
#include "mesh/http/WebServer.h"
#endif
#include <ESPmDNS.h>
#include <esp_wifi.h>
static void WiFiEvent(WiFiEvent_t event);
#elif defined(ARCH_RP2040)
#include <SimpleMDNS.h>
#endif

#ifndef DISABLE_NTP
#include "Throttle.h"
#include <NTPClient.h>
#endif

using namespace concurrency;

// NTP
WiFiUDP ntpUDP;

#ifndef DISABLE_NTP
NTPClient timeClient(ntpUDP, config.network.ntp_server);
#endif

uint8_t wifiDisconnectReason = 0;

// Stores our hostname
char ourHost[16];

// To replace blocking wifi connect delay with a non-blocking sleep
static unsigned long wifiReconnectStartMillis = 0;

#if defined(ARCH_ESP32) && defined(WIFI_BT_FALLBACK_SECS) && (WIFI_BT_FALLBACK_SECS > 0)
// ---- Custom build: Wi-Fi -> Bluetooth fallback (not part of upstream Meshtastic) ----
// ESP32 runs either Wi-Fi or Bluetooth for the app link, chosen at boot. With this option, a node
// that has been without a Wi-Fi connection for WIFI_BT_FALLBACK_SECS reboots with Wi-Fi skipped, so
// Bluetooth starts and a phone can connect directly. LoRa keeps running either way. After
// WIFI_BT_FALLBACK_RETRY_HOURS (0 = never) it reboots to try Wi-Fi again; a power cycle also does.
// With WIFI_BT_PROBE_MINUTES > 0 the retry is a probe instead: see below.
#include "esp_attr.h"
#include "esp_system.h"
#include "mesh/Channels.h"
#if !MESHTASTIC_EXCLUDE_MQTT
#include "mqtt/MQTT.h"
#endif
#ifndef WIFI_BT_FALLBACK_RETRY_HOURS
#define WIFI_BT_FALLBACK_RETRY_HOURS 6
#endif
#ifndef WIFI_BT_PROBE_MINUTES
#define WIFI_BT_PROBE_MINUTES 0
#endif
#ifndef WIFI_BT_PROBE_WINDOW_SECS
#define WIFI_BT_PROBE_WINDOW_SECS 120
#endif
// With WIFI_BT_FALLBACK_ON_INTERNET=1 the WIFI_BT_FALLBACK_SECS timer counts time without internet (as tested
// below) instead of time without a Wi-Fi connection, so a router that is up but offline also leads to Bluetooth.
#ifndef WIFI_BT_FALLBACK_ON_INTERNET
#define WIFI_BT_FALLBACK_ON_INTERNET 0
#endif
// Kept across esp_restart(), not across a power cycle (RTC memory powers up random; the magic guards it).
static RTC_NOINIT_ATTR uint32_t wifiBtFallbackMagic;
static constexpr uint32_t WIFI_BT_FALLBACK_MAGIC = 0xB7F0CA11u;
[[maybe_unused]] static uint32_t wifiDownSinceMs = 0;

static bool wifiBtFallbackActive()
{
    return wifiBtFallbackMagic == WIFI_BT_FALLBACK_MAGIC;
}

#if defined(WIFI_BT_FALLBACK_PROXY) && WIFI_BT_FALLBACK_PROXY
bool wifiBtFallbackOnBluetooth()
{
    return config.network.wifi_enabled && wifiBtFallbackActive();
}
#endif

#if (WIFI_BT_PROBE_MINUTES > 0) || WIFI_BT_FALLBACK_ON_INTERNET
// Internet test: the MQTT server connected (when MQTT is in use), or else a TCP connection to a public host.
static bool wifiBtInternetConfirmed()
{
    if (!WiFi.isConnected())
        return false;
#if !MESHTASTIC_EXCLUDE_MQTT
    const bool mqttDirect = moduleConfig.mqtt.enabled && !moduleConfig.mqtt.proxy_to_client_enabled &&
                            (moduleConfig.mqtt.map_reporting_enabled || channels.anyMqttEnabled());
    if (mqttDirect)
        return mqtt && mqtt->isConnectedDirectly();
#endif
    // MQTT not in use here: a TCP connection to a public host is the internet test, tried at most every 15 s.
    static uint32_t lastTryMs = 0;
    const uint32_t now = millis();
    if (lastTryMs != 0 && now - lastTryMs < 15000UL)
        return false;
    lastTryMs = now ? now : 1;
    WiFiClient probe;
    const bool ok = probe.connect("meshtastic.org", 443, 3000);
    probe.stop();
    return ok;
}

#endif

#if !WIFI_BT_FALLBACK_ON_INTERNET
// Called about once a second from reconnectWiFi() while Wi-Fi is enabled.
static void perhapsFallBackToBluetooth()
{
    if (WiFi.isConnected()) {
        wifiDownSinceMs = 0;
        return;
    }
    const uint32_t now = millis();
    if (wifiDownSinceMs == 0) {
        wifiDownSinceMs = now ? now : 1;
        return;
    }
    if (now - wifiDownSinceMs < (uint32_t)WIFI_BT_FALLBACK_SECS * 1000UL)
        return;
    LOG_WARN("WiFi down for %u s: rebooting into Bluetooth mode", (unsigned)WIFI_BT_FALLBACK_SECS);
    wifiBtFallbackMagic = WIFI_BT_FALLBACK_MAGIC;
    delay(100);
    esp_restart();
}
#endif

#if WIFI_BT_PROBE_MINUTES > 0
// Probe: while in Bluetooth fallback, every WIFI_BT_PROBE_MINUTES the node reboots once into Wi-Fi to test it. It stays
// on Wi-Fi only if the internet is confirmed within WIFI_BT_PROBE_WINDOW_SECS: the MQTT server connected (when MQTT is
// in use), or else a TCP connection to a public host. Otherwise it reboots straight back into Bluetooth. A router whose
// Wi-Fi comes up before its internet link (after a power cut) is therefore not switched to until the internet works.
static RTC_NOINIT_ATTR uint32_t wifiBtProbeMagic;
static constexpr uint32_t WIFI_BT_PROBE_MAGIC = 0x9B0BE5C7u;
static uint32_t wifiProbeStartMs = 0;

static bool wifiBtProbeActive()
{
    return wifiBtProbeMagic == WIFI_BT_PROBE_MAGIC;
}

// Bluetooth fallback boot: first call arms the timer, the next one starts a Wi-Fi probe boot.
static int32_t wifiBtProbeStart()
{
    static bool armed = false;
    if (!armed) {
        armed = true;
        return (int32_t)(WIFI_BT_PROBE_MINUTES * 60000UL);
    }
    LOG_INFO("Bluetooth fallback: rebooting to test WiFi and internet");
    wifiBtProbeMagic = WIFI_BT_PROBE_MAGIC;
    wifiBtFallbackMagic = 0;
    delay(100);
    esp_restart();
    return INT32_MAX;
}

// Probe boot: checked every 2 s until the internet is confirmed or the window runs out.
static int32_t wifiBtProbeCheck()
{
    const uint32_t now = millis();
    if (wifiProbeStartMs == 0)
        wifiProbeStartMs = now ? now : 1;
    if (wifiBtInternetConfirmed()) {
        wifiBtProbeMagic = 0;
        LOG_INFO("WiFi probe: internet confirmed after %u s, staying on WiFi", (unsigned)((now - wifiProbeStartMs) / 1000));
        return INT32_MAX; // done (returning 0 would run again at once)
    }
    if (now - wifiProbeStartMs < (uint32_t)WIFI_BT_PROBE_WINDOW_SECS * 1000UL)
        return 2000;
    LOG_WARN("WiFi probe: no internet within %u s, back to Bluetooth", (unsigned)WIFI_BT_PROBE_WINDOW_SECS);
    wifiBtProbeMagic = 0;
    wifiBtFallbackMagic = WIFI_BT_FALLBACK_MAGIC;
    delay(100);
    esp_restart();
    return INT32_MAX;
}
#endif

#if WIFI_BT_FALLBACK_ON_INTERNET
// Wi-Fi boot: every 2 s, count time without internet; after WIFI_BT_FALLBACK_SECS reboot into Bluetooth mode.
static uint32_t netDownSinceMs = 0;
static int32_t wifiBtInternetWatch()
{
#if WIFI_BT_PROBE_MINUTES > 0
    if (wifiBtProbeActive())
        return 2000; // during a probe boot the probe decides
#endif
    if (!config.network.wifi_enabled)
        return INT32_MAX;
    if (wifiBtInternetConfirmed()) {
        netDownSinceMs = 0;
        return 2000;
    }
    const uint32_t now = millis();
    if (netDownSinceMs == 0) {
        netDownSinceMs = now ? now : 1;
        return 2000;
    }
    if (now - netDownSinceMs < (uint32_t)WIFI_BT_FALLBACK_SECS * 1000UL)
        return 2000;
    LOG_WARN("No internet for %u s: rebooting into Bluetooth mode", (unsigned)WIFI_BT_FALLBACK_SECS);
    wifiBtFallbackMagic = WIFI_BT_FALLBACK_MAGIC;
    delay(100);
    esp_restart();
    return INT32_MAX;
}
#endif

#if (WIFI_BT_PROBE_MINUTES <= 0) && (WIFI_BT_FALLBACK_RETRY_HOURS > 0)
static int32_t wifiBtFallbackRetry()
{
    static bool armed = false;
    if (!armed) {
        armed = true;
        return (int32_t)(WIFI_BT_FALLBACK_RETRY_HOURS * 3600000UL);
    }
    LOG_INFO("Bluetooth fallback: rebooting to try WiFi again");
    wifiBtFallbackMagic = 0;
    delay(100);
    esp_restart();
    return 0;
}
#endif
#endif
static bool wifiReconnectPending = false;

bool APStartupComplete = 0;

unsigned long lastrun_ntp = 0;

bool needReconnect = true;   // If we create our reconnector, run it once at the beginning
bool isReconnecting = false; // If we are currently reconnecting
#if defined(USE_WS5500) || defined(USE_CH390D)
static volatile bool ethNetworkConnectedPending = false;
#endif

WiFiUDP syslogClient;
meshtastic::Syslog syslog(syslogClient);

Periodic *wifiReconnect;

#if defined(ARCH_ESP32) && defined(WIFI_BT_FIRST) && WIFI_BT_FIRST
// ---- Custom build: Bluetooth first, Wi-Fi fallback (not part of upstream Meshtastic) ----
// Boots on Bluetooth. After WIFI_BT_FIRST_LOST_SECS without a phone it reboots onto Wi-Fi, joins the strongest
// stored network that gives internet, and after WIFI_BT_FIRST_CHECK_MINUTES reboots onto Bluetooth to look for the phone.
#if defined(WIFI_BT_FALLBACK_SECS) && (WIFI_BT_FALLBACK_SECS > 0)
#error "WIFI_BT_FIRST and WIFI_BT_FALLBACK_SECS are alternatives: build with one of them"
#endif
#include "FSCommon.h"
#include "SPILock.h"
#include "Throttle.h"
#include "esp_attr.h"
#include "esp_system.h"
#include "mesh/Channels.h"
#include "mesh/wifi/WifiBtFirst.h"
#if !MESHTASTIC_EXCLUDE_MQTT
#include "mqtt/MQTT.h"
#endif
#ifndef WIFI_BT_FIRST_LOST_SECS
#define WIFI_BT_FIRST_LOST_SECS 300
#endif
#ifndef WIFI_BT_FIRST_CHECK_MINUTES
#define WIFI_BT_FIRST_CHECK_MINUTES 15
#endif
#ifndef WIFI_BT_FIRST_NET_SECS
#define WIFI_BT_FIRST_NET_SECS 120
#endif
#define WIFI_BT_FIRST_LIST_FILE "/prefs/wifi_networks.txt"

// Kept across esp_restart(), not across a power cycle (RTC memory powers up random; the magic guards it).
static RTC_NOINIT_ATTR uint32_t wifiBtFirstMagic;
static constexpr uint32_t WIFI_BT_FIRST_MAGIC = 0x3F1B0A7Du;
static wifibtfirst::Net wifiNets[wifibtfirst::MAX_NETS];
static int wifiNetCount = -1; // not loaded yet
static int wifiOrder[wifibtfirst::MAX_NETS];
static wifibtfirst::BtWatch btWatch;
static wifibtfirst::WifiPicker wifiPicker;
static const wifibtfirst::Net *wifiActiveNet = nullptr;

static bool wifiBtFirstWifiBoot()
{
    static int8_t wifiBoot = -1;
    if (wifiBoot < 0) {
        wifiBoot = (wifiBtFirstMagic == WIFI_BT_FIRST_MAGIC) ? 1 : 0;
        wifiBtFirstMagic = 0; // one boot only: a crash or any other restart comes back on Bluetooth
    }
    return wifiBoot == 1;
}

// The list file's networks plus the one in the radio's config, loaded once per boot.
static int wifiBtFirstLoadNets()
{
    if (wifiNetCount >= 0)
        return wifiNetCount;
    char buf[(sizeof(wifibtfirst::Net) + 4) * wifibtfirst::MAX_FILE_NETS];
    size_t len = 0;
    spiLock->lock();
    File f = FSCom.open(WIFI_BT_FIRST_LIST_FILE, FILE_O_READ);
    if (f) {
        len = f.read((uint8_t *)buf, sizeof(buf));
        f.close();
    }
    spiLock->unlock();
    int n = wifibtfirst::parseNetList(buf, len, wifiNets, wifibtfirst::MAX_FILE_NETS);
    wifibtfirst::Net cfg = {};
    strncpy(cfg.ssid, config.network.wifi_ssid, sizeof(cfg.ssid) - 1);
    strncpy(cfg.psk, config.network.wifi_psk, sizeof(cfg.psk) - 1);
    n = wifibtfirst::addUnique(wifiNets, n, wifibtfirst::MAX_NETS, cfg);
    wifiNetCount = n;
    return n;
}

bool wifiBtFirstOnWifi()
{
    return config.network.wifi_enabled && wifiBtFirstWifiBoot() && wifiBtFirstLoadNets() > 0;
}

static const char *wifiSsidToUse()
{
    return wifiActiveNet ? wifiActiveNet->ssid : config.network.wifi_ssid;
}

static const char *wifiPskToUse()
{
    return wifiActiveNet ? wifiActiveNet->psk : config.network.wifi_psk;
}

// On a Wi-Fi boot the MQTT server connected counts as internet (the proxy is off then), else a TCP connection.
static bool wifiBtFirstInternetConfirmed()
{
    if (!WiFi.isConnected())
        return false;
#if !MESHTASTIC_EXCLUDE_MQTT
    if (moduleConfig.mqtt.enabled && (moduleConfig.mqtt.map_reporting_enabled || channels.anyMqttEnabled()))
        return mqtt && mqtt->isConnectedDirectly();
#endif
    static uint32_t lastTryMs = 0;
    static bool lastOk = false;
    if (lastTryMs != 0 && Throttle::isWithinTimespanMs(lastTryMs, 15000))
        return lastOk;
    lastTryMs = Time::skipZero(Time::getMillis());
    WiFiClient probe;
    lastOk = probe.connect("meshtastic.org", 443, 3000);
    probe.stop();
    return lastOk;
}

static int32_t btWatchRun()
{
    const bool phone = nimbleBluetooth && nimbleBluetooth->isConnected();
    if (!btWatch.update(Time::getMillis(), phone, (uint32_t)WIFI_BT_FIRST_LOST_SECS * 1000UL))
        return 2000;
    LOG_WARN("No phone on Bluetooth for %u s: rebooting onto WiFi", (unsigned)WIFI_BT_FIRST_LOST_SECS);
    wifiBtFirstMagic = WIFI_BT_FIRST_MAGIC;
    delay(100);
    esp_restart();
    return INT32_MAX;
}

static int32_t wifiPickRun()
{
    const bool wasOk = wifiPicker.confirmed();
    switch (wifiPicker.update(Time::getMillis(), wifiBtFirstInternetConfirmed())) {
    case wifibtfirst::WifiPicker::CONNECT:
        LOG_WARN("WiFi: no internet on %s for %u s", wifiSsidToUse(), (unsigned)WIFI_BT_FIRST_NET_SECS);
        wifiActiveNet = &wifiNets[wifiOrder[wifiPicker.current()]];
        LOG_INFO("WiFi: trying %s", wifiActiveNet->ssid);
        needReconnect = true;
        if (wifiReconnect)
            wifiReconnect->setIntervalFromNow(1000);
        break;
    case wifibtfirst::WifiPicker::CHECK_PHONE:
        LOG_INFO("WiFi: %u min up, rebooting onto Bluetooth to look for the phone", (unsigned)WIFI_BT_FIRST_CHECK_MINUTES);
        delay(100);
        esp_restart();
        return INT32_MAX;
    default:
        if (!wasOk && wifiPicker.confirmed())
            LOG_INFO("WiFi: internet confirmed on %s", wifiSsidToUse());
        break;
    }
    return 2000;
}

// From initWifi(): false on a Bluetooth boot (Wi-Fi skipped), true on a Wi-Fi boot once the first network is picked.
static bool wifiBtFirstStartWifi()
{
    const int n = wifiBtFirstLoadNets();
    if (n == 0) {
        LOG_WARN("Bluetooth first: no WiFi networks stored, Bluetooth only");
        return false;
    }
    if (!wifiBtFirstWifiBoot()) {
        LOG_INFO("Bluetooth first: %d WiFi network(s) stored, WiFi after %u s without a phone", n,
                 (unsigned)WIFI_BT_FIRST_LOST_SECS);
        new concurrency::Periodic("BtWatch", btWatchRun);
        return false;
    }
    WiFi.mode(WIFI_STA);
    const int found = WiFi.scanNetworks(); // blocks a few seconds, before any connection starts
    constexpr int MAX_SCAN = 32;
    String names[MAX_SCAN];
    const char *ssids[MAX_SCAN];
    int32_t rssi[MAX_SCAN];
    const int nScan = found > 0 ? (found < MAX_SCAN ? found : MAX_SCAN) : 0;
    for (int i = 0; i < nScan; i++) {
        names[i] = WiFi.SSID(i);
        ssids[i] = names[i].c_str();
        rssi[i] = WiFi.RSSI(i);
    }
    wifibtfirst::tryOrder(wifiNets, n, ssids, rssi, nScan, wifiOrder);
    WiFi.scanDelete();
    wifiActiveNet = &wifiNets[wifiOrder[0]];
    wifiPicker.begin(Time::getMillis(), n, (uint32_t)WIFI_BT_FIRST_NET_SECS * 1000UL,
                     (uint32_t)WIFI_BT_FIRST_CHECK_MINUTES * 60000UL);
    LOG_INFO("WiFi boot: %d network(s) stored, %d access point(s) seen, trying %s first", n, nScan, wifiActiveNet->ssid);
    new concurrency::Periodic("WifiPick", wifiPickRun);
    return true;
}
#else
static inline const char *wifiSsidToUse()
{
    return config.network.wifi_ssid;
}

static inline const char *wifiPskToUse()
{
    return config.network.wifi_psk;
}
#endif

#if defined(USE_WS5500) || defined(USE_CH390D)
static void onNetworkConnected();
static uint32_t lastEthIP = 0;
static int32_t ethNetworkConnectedPoll()
{
    if (ethNetworkConnectedPending) {
        ethNetworkConnectedPending = false;
        uint32_t ip = (uint32_t)ETH.localIP();
        bool ipChanged = APStartupComplete && ip != 0 && ip != lastEthIP;
        onNetworkConnected();
        if (ipChanged) {
            LOG_INFO("Ethernet IP changed (%u.%u.%u.%u), restarting mDNS", ip & 0xff, (ip >> 8) & 0xff, (ip >> 16) & 0xff,
                     (ip >> 24) & 0xff);
            MDNS.end();
            if (MDNS.begin("Meshtastic")) {
                MDNS.addService("meshtastic", "tcp", SERVER_API_DEFAULT_PORT);
                MDNS.addServiceTxt("meshtastic", "tcp", "shortname", String(owner.short_name));
                MDNS.addServiceTxt("meshtastic", "tcp", "id", String(nodeDB->getNodeId().c_str()));
                MDNS.addServiceTxt("meshtastic", "tcp", "pio_env", optstr(APP_ENV));
            }
        }
        if (ip != 0)
            lastEthIP = ip;
    }
    return 500;
}
#endif

#if defined(USE_WS5500) || defined(USE_CH390D)
// Needs the netif, so only valid after ETH.begin(). Failures fall back to DHCP
static void applyEthStaticIp()
{
    if (config.network.address_mode != meshtastic_Config_NetworkConfig_AddressMode_STATIC)
        return;

    if (config.network.ipv4_config.ip == 0)
        LOG_WARN("Static address mode but no IP configured, using DHCP");
    else if (!ETH.config(config.network.ipv4_config.ip, config.network.ipv4_config.gateway, config.network.ipv4_config.subnet,
                         config.network.ipv4_config.dns))
        LOG_ERROR("Failed to apply static IP to Ethernet, using DHCP");
}
#endif

#ifdef USE_WS5500
// Startup Ethernet
bool initEthernet()
{
    if (!config.network.eth_enabled)
        return false;

    // Register before begin(): static config can fire ETH_GOT_IP immediately
    WiFi.onEvent(WiFiEvent);

#ifdef ETH_SHARED_SPI
    // SharedBusEthernet takes spiLock around every W5500 transfer; Arduino's ETH cannot.
    if (!ETH.begin())
        return false;
#else
    if (!ETH.begin(ETH_PHY_W5500, 1, ETH_CS_PIN, ETH_INT_PIN, ETH_RST_PIN, SPI3_HOST, ETH_SCLK_PIN, ETH_MISO_PIN, ETH_MOSI_PIN))
        return false;
#endif

    applyEthStaticIp();
#if !MESHTASTIC_EXCLUDE_WEBSERVER
    createSSLCert(); // For WebServer
#endif
    new concurrency::Periodic("EthConnect", ethNetworkConnectedPoll);
    return true;
}
#endif

#ifdef USE_CH390D
// Startup Ethernet
bool initEthernet()
{
    if (!config.network.eth_enabled)
        return false;

    // Configure CH390
    ch390_config_t ch390_conf = CH390_DEFAULT_CONFIG();
    ch390_conf.spi_host = SPI3_HOST;
    ch390_conf.spi_cs_gpio = ETH_CS_PIN;
    ch390_conf.spi_sck_gpio = ETH_SCLK_PIN;
    ch390_conf.spi_mosi_gpio = ETH_MOSI_PIN;
    ch390_conf.spi_miso_gpio = ETH_MISO_PIN;
    ch390_conf.int_gpio = ETH_INT_PIN;
#ifdef ETH_RST_PIN
    ch390_conf.reset_gpio = ETH_RST_PIN;
#else
    ch390_conf.reset_gpio = -1;
#endif
    ch390_conf.spi_clock_mhz = 20;

    // Register before begin(): static config can fire ETH_GOT_IP immediately
    WiFi.onEvent(WiFiEvent);

    if (!ETH.begin(ch390_conf))
        return false;

    applyEthStaticIp();
#if !MESHTASTIC_EXCLUDE_WEBSERVER
    createSSLCert(); // For WebServer
#endif
    new concurrency::Periodic("EthConnect", ethNetworkConnectedPoll);
    return true;
}
#endif

static void onNetworkConnected()
{
    if (!APStartupComplete) {
        // Start web server
        LOG_INFO("Start network services");

        // start mdns
        if (!MDNS.begin("Meshtastic")) {
            LOG_ERROR("mDNS setup failed");
        } else {
            LOG_INFO("mDNS Host: Meshtastic.local");
            MDNS.addService("meshtastic", "tcp", SERVER_API_DEFAULT_PORT);
// ESPmDNS (ESP32) and SimpleMDNS (RP2040) have slightly different APIs for adding TXT records
#ifdef ARCH_ESP32
            MDNS.addServiceTxt("meshtastic", "tcp", "shortname", String(owner.short_name));
            MDNS.addServiceTxt("meshtastic", "tcp", "id", String(nodeDB->getNodeId().c_str()));
            MDNS.addServiceTxt("meshtastic", "tcp", "pio_env", optstr(APP_ENV));
            // ESP32 prints obtained IP address in WiFiEvent
#elif defined(ARCH_RP2040)
            MDNS.addServiceTxt("meshtastic", "shortname", owner.short_name);
            MDNS.addServiceTxt("meshtastic", "id", nodeDB->getNodeId().c_str());
            MDNS.addServiceTxt("meshtastic", "pio_env", optstr(APP_ENV));
            LOG_INFO("Obtained IP address: %s", WiFi.localIP().toString().c_str());
#endif
        }

#ifndef DISABLE_NTP
        LOG_INFO("Start NTP time client");
        timeClient.begin();
        timeClient.setUpdateInterval(60 * 60); // Update once an hour
#endif

        if (config.network.rsyslog_server[0]) {
            LOG_INFO("Start Syslog client");
            // Defaults
            int serverPort = 514;
            const char *serverAddr = config.network.rsyslog_server;
            String server = String(serverAddr);
            int delimIndex = server.indexOf(':');
            if (delimIndex > 0) {
                String port = server.substring(delimIndex + 1, server.length());
                server[delimIndex] = 0;
                serverPort = port.toInt();
                serverAddr = server.c_str();
            }
            syslog.server(serverAddr, serverPort);
            syslog.deviceHostname(getDeviceName());
            syslog.appName("Meshtastic");
            syslog.defaultPriority(LOGLEVEL_USER);
            syslog.enable();
        }

#if defined(ARCH_ESP32) && !MESHTASTIC_EXCLUDE_WEBSERVER
        if (config.display.displaymode != meshtastic_Config_DisplayConfig_DisplayMode_COLOR) {
            initWebServer();
        }
#endif
#if !MESHTASTIC_EXCLUDE_SOCKETAPI
        if (config.display.displaymode != meshtastic_Config_DisplayConfig_DisplayMode_COLOR) {
            initApiServer();
        }
#endif
        APStartupComplete = true;
    }

#if HAS_UDP_MULTICAST
    if (udpHandler && config.network.enabled_protocols & meshtastic_Config_NetworkConfig_ProtocolFlags_UDP_BROADCAST) {
        udpHandler->start();
    }
#endif
}

static int32_t reconnectWiFi()
{
    const char *wifiName = wifiSsidToUse();
    const char *wifiPsw = wifiPskToUse();

    if (config.network.wifi_enabled && needReconnect) {

        if (!*wifiPsw) // Treat empty password as no password
            wifiPsw = NULL;

        needReconnect = false;
        isReconnecting = true;

        // Make sure we clear old connection credentials
#ifdef ARCH_ESP32
        WiFi.disconnect(false, true);
#elif defined(ARCH_RP2040)
        WiFi.disconnect(false);
#endif
        LOG_INFO("Reconnecting to WiFi access point %s", wifiName);

        // Start the non-blocking wait for 5 seconds
        wifiReconnectStartMillis = millis();
        wifiReconnectPending = true;
        // Do not attempt to connect yet, wait for the next invocation
        return 5000; // Schedule next check soon
    }

    // Check if we are ready to proceed with the WiFi connection after the 5s wait
    if (wifiReconnectPending) {
        if (millis() - wifiReconnectStartMillis >= 5000) {
            if (!WiFi.isConnected()) {
#ifdef CONFIG_IDF_TARGET_ESP32C3
                WiFi.mode(WIFI_MODE_NULL);
                WiFi.useStaticBuffers(true);
                WiFi.mode(WIFI_STA);
#endif
                WiFi.begin(wifiName, wifiPsw);
            }
            isReconnecting = false;
            wifiReconnectPending = false;
        } else {
            // Still waiting for 5s to elapse
            return 100; // Check again soon
        }
    }

#ifndef DISABLE_NTP
    if (WiFi.isConnected() && (!Throttle::isWithinTimespanMs(lastrun_ntp, 43200000) || (lastrun_ntp == 0))) { // every 12 hours
        LOG_DEBUG("Update NTP time from %s", config.network.ntp_server);
        if (timeClient.forceUpdate()) {
            LOG_DEBUG("NTP success - set RTCQualityNTP if needed");

            struct timeval tv;
            tv.tv_sec = timeClient.getEpochTime();
            tv.tv_usec = 0;

            perhapsSetRTC(RTCQualityNTP, &tv);
            lastrun_ntp = Time::skipZero(Time::getMillis());
        } else {
            LOG_DEBUG("NTP Update failed");
        }
    }
#endif

#if defined(ARCH_ESP32) && defined(WIFI_BT_FALLBACK_SECS) && (WIFI_BT_FALLBACK_SECS > 0) && !WIFI_BT_FALLBACK_ON_INTERNET
    if (config.network.wifi_enabled)
        perhapsFallBackToBluetooth();
#endif

    if (config.network.wifi_enabled && !WiFi.isConnected()) {
#ifdef ARCH_RP2040 // (ESP32 handles this in WiFiEvent)
        needReconnect = APStartupComplete;
#endif
        return 1000; // check once per second
    } else {
        onNetworkConnected(); // will only do anything once (guarded by APStartupComplete)
#ifndef DISABLE_NTP
        if (lastrun_ntp == 0)
            return 5000; // NTP not yet synced, retry sooner
#endif
        return 300000; // every 5 minutes
    }
}

bool isWifiAvailable()
{
#if defined(ARCH_ESP32) && defined(WIFI_BT_FIRST) && WIFI_BT_FIRST
    if (config.network.wifi_enabled)
        return wifiBtFirstOnWifi(); // Bluetooth boot: Wi-Fi is skipped, so Bluetooth may start
#endif
#if defined(ARCH_ESP32) && defined(WIFI_BT_FALLBACK_SECS) && (WIFI_BT_FALLBACK_SECS > 0)
    if (wifiBtFallbackActive())
        return false; // Bluetooth fallback boot: Wi-Fi is skipped, so Bluetooth may start
#endif

    if (config.network.wifi_enabled && (config.network.wifi_ssid[0])) {
        return true;
#if defined(USE_WS5500) || defined(USE_CH390D)
    } else if (config.network.eth_enabled) {
        return true;
#endif
#ifndef ARCH_PORTDUINO
    } else if (WiFi.status() == WL_CONNECTED) {
        // it's likely we have wifi now, but user intends to turn it off in config!
        return true;
#endif
    } else {
        return false;
    }
}

// Disable WiFi
void deinitWifi()
{
    LOG_INFO("WiFi deinit");

    if (isWifiAvailable()) {
#ifdef ARCH_ESP32
        WiFi.disconnect(true, false);
#elif defined(ARCH_RP2040)
        WiFi.disconnect(true);
#endif
        WiFi.mode(WIFI_OFF);
        LOG_INFO("WiFi Turned Off");
        // WiFi.printDiag(Serial);
    }
}

// Startup WiFi
bool initWifi()
{
#if defined(ARCH_ESP32) && defined(WIFI_BT_FIRST) && WIFI_BT_FIRST
    if (config.network.wifi_enabled && !wifiBtFirstStartWifi())
        return false;
#endif
#if defined(ARCH_ESP32) && defined(WIFI_BT_FALLBACK_SECS) && (WIFI_BT_FALLBACK_SECS > 0)
    if (config.network.wifi_enabled && wifiBtFallbackActive()) {
        LOG_WARN("Bluetooth fallback active: WiFi skipped this boot");
#if WIFI_BT_PROBE_MINUTES > 0
        new concurrency::Periodic("WifiProbeStart", wifiBtProbeStart);
#elif WIFI_BT_FALLBACK_RETRY_HOURS > 0
        new concurrency::Periodic("WifiRetry", wifiBtFallbackRetry);
#endif
        return false;
    }
#if WIFI_BT_PROBE_MINUTES > 0
    if (wifiBtProbeActive()) {
        if (config.network.wifi_enabled && config.network.wifi_ssid[0]) {
            LOG_INFO("WiFi probe boot: testing for internet for up to %u s", (unsigned)WIFI_BT_PROBE_WINDOW_SECS);
            new concurrency::Periodic("WifiProbe", wifiBtProbeCheck);
        } else {
            wifiBtProbeMagic = 0; // Wi-Fi was turned off since: nothing to test
        }
    }
#endif
#if WIFI_BT_FALLBACK_ON_INTERNET
    if (config.network.wifi_enabled && config.network.wifi_ssid[0])
        new concurrency::Periodic("NetWatch", wifiBtInternetWatch);
#endif
#endif
    if (config.network.wifi_enabled && wifiSsidToUse()[0]) {

        const char *wifiName = wifiSsidToUse();
        const char *wifiPsw = wifiPskToUse();

#ifndef ARCH_RP2040
        WiFi.persistent(false); // Disable flash storage for WiFi credentials
#endif
        if (!*wifiPsw) // Treat empty password as no password
            wifiPsw = NULL;

        if (*wifiName) {
            uint8_t dmac[6];
            getMacAddr(dmac);
            snprintf(ourHost, sizeof(ourHost), "Meshtastic-%02x%02x", dmac[4], dmac[5]);

            WiFi.mode(WIFI_STA);
            WiFi.setHostname(ourHost);

            if (config.network.address_mode == meshtastic_Config_NetworkConfig_AddressMode_STATIC &&
                config.network.ipv4_config.ip != 0) {
#ifdef ARCH_ESP32
                WiFi.config(config.network.ipv4_config.ip, config.network.ipv4_config.gateway, config.network.ipv4_config.subnet,
                            config.network.ipv4_config.dns);
#elif defined(ARCH_RP2040)
                WiFi.config(config.network.ipv4_config.ip, config.network.ipv4_config.dns, config.network.ipv4_config.gateway,
                            config.network.ipv4_config.subnet);
#endif
            }
#ifdef ARCH_ESP32
            // Register WiFi event handler BEFORE createSSLCert() to prevent race condition:
            // Without this, WiFi can auto-reconnect during cert generation and fire GOT_IP
            // before the handler is registered, causing onNetworkConnected() to never run.
            WiFi.onEvent(WiFiEvent);
            WiFi.setAutoReconnect(true);
            WiFi.setSleep(false);

            // This is needed to improve performance.
            esp_wifi_set_ps(WIFI_PS_NONE); // Disable radio power saving

            WiFi.onEvent(
                [](WiFiEvent_t event, WiFiEventInfo_t info) {
                    LOG_WARN("WiFi lost connection. Reason: %d", info.wifi_sta_disconnected.reason);

                    /*
                        If we are disconnected from the AP for some reason,
                        save the error code.

                        For a reference to the codes:
                            https://docs.espressif.com/projects/esp-idf/en/latest/esp32/api-guides/wifi.html#wi-fi-reason-code
                    */
                    wifiDisconnectReason = info.wifi_sta_disconnected.reason;
                },
                WiFiEvent_t::ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
#endif

#ifndef ARCH_RP2040
#if !MESHTASTIC_EXCLUDE_WEBSERVER
            createSSLCert(); // For WebServer - called after WiFi.onEvent() to avoid race condition
#endif
#endif
            LOG_DEBUG("JOINING WIFI soon: ssid=%s", wifiName);
            wifiReconnect = new Periodic("WifiConnect", reconnectWiFi);
        }
        return true;
    } else {
        LOG_INFO("Not using WIFI");
        return false;
    }
}

#ifdef ARCH_ESP32
#if ESP_ARDUINO_VERSION <= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
// Most of the next 12 lines of code are adapted from espressif/arduino-esp32
// Licensed under the GNU Lesser General Public License v2.1
// https://github.com/espressif/arduino-esp32/blob/1f038677eb2eaf5e9ca6b6074486803c15468bed/libraries/WiFi/src/WiFiSTA.cpp#L755
esp_netif_t *get_esp_interface_netif(esp_interface_t interface);
IPv6Address GlobalIPv6()
{
    esp_ip6_addr_t addr;
    if (WiFiGenericClass::getMode() == WIFI_MODE_NULL) {
        return IPv6Address();
    }
    if (esp_netif_get_ip6_global(get_esp_interface_netif(ESP_IF_WIFI_STA), &addr)) {
        return IPv6Address();
    }
    return IPv6Address(addr.addr);
}
#endif
// Called by the Espressif SDK to
static void WiFiEvent(WiFiEvent_t event)
{
    LOG_DEBUG("Network-Event %d: ", event);

    switch (event) {
    case ARDUINO_EVENT_WIFI_READY:
        LOG_INFO("WiFi interface ready");
        break;
    case ARDUINO_EVENT_WIFI_SCAN_DONE:
        LOG_INFO("Completed scan for access points");
        break;
    case ARDUINO_EVENT_WIFI_STA_START:
        LOG_INFO("WiFi station started");
        break;
    case ARDUINO_EVENT_WIFI_STA_STOP:
        LOG_INFO("WiFi station stopped");
        syslog.disable();
        break;
    case ARDUINO_EVENT_WIFI_STA_CONNECTED:
        LOG_INFO("Connected to access point");
        if (config.network.ipv6_enabled) {
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
            if (!WiFi.enableIPv6()) {
                LOG_WARN("Failed to enable IPv6");
            }
#else
            if (!WiFi.enableIpV6()) {
                LOG_WARN("Failed to enable IPv6");
            }
#endif
        }
#ifdef WIFI_LED
        digitalWrite(WIFI_LED, LOW ^ WIFI_STATE_ON);
#endif
        break;
    case ARDUINO_EVENT_WIFI_STA_DISCONNECTED:
        LOG_INFO("Disconnected from WiFi access point");
#ifdef WIFI_LED
        digitalWrite(WIFI_LED, HIGH ^ WIFI_STATE_ON);
#endif
#if HAS_UDP_MULTICAST
        if (udpHandler) {
            udpHandler->stop();
        }
#endif
        if (!isReconnecting) {
            WiFi.disconnect(false, true);
            syslog.disable();
            needReconnect = true;
            wifiReconnect->setIntervalFromNow(1000);
        }
        break;
    case ARDUINO_EVENT_WIFI_STA_AUTHMODE_CHANGE:
        LOG_INFO("AP auth mode changed");
        break;
    case ARDUINO_EVENT_WIFI_STA_GOT_IP:
        LOG_INFO("Obtained IP address: %s", WiFi.localIP().toString().c_str());
        onNetworkConnected();
        break;
    case ARDUINO_EVENT_WIFI_STA_GOT_IP6:
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
        LOG_INFO("Obtained Local IP6 address: %s", WiFi.linkLocalIPv6().toString().c_str());
        LOG_INFO("Obtained GlobalIP6 address: %s", WiFi.globalIPv6().toString().c_str());
#else
        LOG_INFO("Obtained Local IP6 address: %s", WiFi.localIPv6().toString().c_str());
        LOG_INFO("Obtained GlobalIP6 address: %s", GlobalIPv6().toString().c_str());
#endif
        break;
    case ARDUINO_EVENT_WIFI_STA_LOST_IP:
        LOG_INFO("Lost IP address, reset to 0");
#if HAS_UDP_MULTICAST
        if (udpHandler) {
            udpHandler->stop();
        }
#endif
        if (!isReconnecting) {
            WiFi.disconnect(false, true);
            syslog.disable();
            needReconnect = true;
            wifiReconnect->setIntervalFromNow(1000);
        }
        break;
    case ARDUINO_EVENT_WPS_ER_SUCCESS:
        LOG_INFO("WPS: succeeded in enrollee mode");
        break;
    case ARDUINO_EVENT_WPS_ER_FAILED:
        LOG_INFO("WPS: failed in enrollee mode");
        break;
    case ARDUINO_EVENT_WPS_ER_TIMEOUT:
        LOG_INFO("WPS: timeout in enrollee mode");
        break;
    case ARDUINO_EVENT_WPS_ER_PIN:
        LOG_INFO("WPS: pin code in enrollee mode");
        break;
    case ARDUINO_EVENT_WPS_ER_PBC_OVERLAP:
        LOG_INFO("WPS: push button overlap in enrollee mode");
        break;
    case ARDUINO_EVENT_WIFI_AP_START:
        LOG_INFO("WiFi access point started");
#ifdef WIFI_LED
        digitalWrite(WIFI_LED, LOW ^ WIFI_STATE_ON);
#endif
        break;
    case ARDUINO_EVENT_WIFI_AP_STOP:
        LOG_INFO("WiFi access point stopped");
#ifdef WIFI_LED
        digitalWrite(WIFI_LED, HIGH ^ WIFI_STATE_ON);
#endif
        break;
    case ARDUINO_EVENT_WIFI_AP_STACONNECTED:
        LOG_INFO("Client connected");
        break;
    case ARDUINO_EVENT_WIFI_AP_STADISCONNECTED:
        LOG_INFO("Client disconnected");
        break;
    case ARDUINO_EVENT_WIFI_AP_STAIPASSIGNED:
        LOG_INFO("Assigned IP address to client");
        break;
    case ARDUINO_EVENT_WIFI_AP_PROBEREQRECVED:
        LOG_INFO("Received probe request");
        break;
    case ARDUINO_EVENT_WIFI_AP_GOT_IP6:
        LOG_INFO("IPv6 is preferred");
        break;
    case ARDUINO_EVENT_WIFI_FTM_REPORT:
        LOG_INFO("Fast Transition Management report");
        break;
    case ARDUINO_EVENT_ETH_START:
        LOG_INFO("Ethernet started");
        break;
    case ARDUINO_EVENT_ETH_STOP:
        syslog.disable();
        LOG_INFO("Ethernet stopped");
        break;
    case ARDUINO_EVENT_ETH_CONNECTED:
        LOG_INFO("Ethernet connected");
        break;
    case ARDUINO_EVENT_ETH_DISCONNECTED:
        syslog.disable();
#if HAS_UDP_MULTICAST
        if (udpHandler) {
            udpHandler->stop();
        }
#endif
        LOG_INFO("Ethernet disconnected");
        break;
    case ARDUINO_EVENT_ETH_GOT_IP:
#if defined(USE_WS5500) || defined(USE_CH390D)
        LOG_INFO("Obtained IP address: %s, %u Mbps, %s", ETH.localIP().toString().c_str(), ETH.linkSpeed(),
                 ETH.fullDuplex() ? "FULL_DUPLEX" : "HALF_DUPLEX");
        ethNetworkConnectedPending = true;
#endif
        break;
    case ARDUINO_EVENT_ETH_GOT_IP6:
#if defined(USE_CH390D)
        // The CH390 driver's ETH class doesn't expose the IPv6 address getters
        LOG_INFO("Obtained IP6 address");
#elif defined(USE_WS5500)
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
        LOG_INFO("Obtained Local IP6 address: %s", ETH.linkLocalIPv6().toString().c_str());
        LOG_INFO("Obtained GlobalIP6 address: %s", ETH.globalIPv6().toString().c_str());
#else
        LOG_INFO("Obtained IP6 address: %s", ETH.localIPv6().toString().c_str());
#endif
#endif
        break;
    case ARDUINO_EVENT_SC_SCAN_DONE:
        LOG_INFO("SmartConfig: Scan done");
        break;
    case ARDUINO_EVENT_SC_FOUND_CHANNEL:
        LOG_INFO("SmartConfig: Found channel");
        break;
    case ARDUINO_EVENT_SC_GOT_SSID_PSWD:
        LOG_INFO("SmartConfig: Got SSID and password");
        break;
    case ARDUINO_EVENT_SC_SEND_ACK_DONE:
        LOG_INFO("SmartConfig: Send ACK done");
        break;
    case ARDUINO_EVENT_PROV_INIT:
        LOG_INFO("Provision Init");
        break;
    case ARDUINO_EVENT_PROV_DEINIT:
        LOG_INFO("Provision Stopped");
        break;
    case ARDUINO_EVENT_PROV_START:
        LOG_INFO("Provision Started");
        break;
    case ARDUINO_EVENT_PROV_END:
        LOG_INFO("Provision End");
        break;
    case ARDUINO_EVENT_PROV_CRED_RECV:
        LOG_INFO("Provision Credentials received");
        break;
    case ARDUINO_EVENT_PROV_CRED_FAIL:
        LOG_INFO("Provision Credentials failed");
        break;
    case ARDUINO_EVENT_PROV_CRED_SUCCESS:
        LOG_INFO("Provision Credentials success");
        break;
    default:
        break;
    }
}
#endif

uint8_t getWifiDisconnectReason()
{
    return wifiDisconnectReason;
}
#endif // HAS_WIFI
