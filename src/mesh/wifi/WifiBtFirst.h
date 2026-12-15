#pragma once
// Custom build option WIFI_BT_FIRST (not upstream): Bluetooth is the app link, Wi-Fi is the fallback.
// Pure logic, no Arduino calls, so it runs in a host test; WiFiAPClient.cpp does the hardware side.
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace wifibtfirst
{

constexpr int MAX_FILE_NETS = 3;
constexpr int MAX_NETS = MAX_FILE_NETS + 1; // the file's networks plus the one in the radio's config

struct Net {
    char ssid[33];
    char psk[65];
};

// Wrap-safe: true once intervalMs has passed since sinceMs.
inline bool elapsed(uint32_t nowMs, uint32_t sinceMs, uint32_t intervalMs)
{
    return (uint32_t)(nowMs - sinceMs) >= intervalMs;
}

// Copies one line (without \n or a trailing \r) into dst. False if it doesn't fit.
inline bool takeLine(const char *&p, const char *end, char *dst, size_t dstSize)
{
    const char *nl = (const char *)memchr(p, '\n', (size_t)(end - p));
    const char *lineEnd = nl ? nl : end;
    size_t n = (size_t)(lineEnd - p);
    if (n > 0 && p[n - 1] == '\r')
        n--;
    const bool fits = n < dstSize;
    if (fits) {
        memcpy(dst, p, n);
        dst[n] = '\0';
    }
    p = nl ? nl + 1 : end;
    return fits;
}

// The list file holds up to MAX_FILE_NETS entries: an SSID line, then a password line (empty = open network).
// Entries with an empty or over-long SSID or password are skipped. Returns the number kept.
inline int parseNetList(const char *text, size_t len, Net *out, int max)
{
    const char *p = text;
    const char *end = text + len;
    int n = 0;
    while (p < end && n < max) {
        Net net;
        const bool ssidOk = takeLine(p, end, net.ssid, sizeof(net.ssid));
        const bool pskOk = takeLine(p, end, net.psk, sizeof(net.psk));
        if (ssidOk && pskOk && net.ssid[0])
            out[n++] = net;
    }
    return n;
}

// Adds net unless an entry with the same SSID is already there. Returns the new count.
inline int addUnique(Net *nets, int n, int max, const Net &net)
{
    if (!net.ssid[0] || n >= max)
        return n;
    for (int i = 0; i < n; i++)
        if (strcmp(nets[i].ssid, net.ssid) == 0)
            return n;
    nets[n] = net;
    return n + 1;
}

// Order to try the stored networks: those seen in the scan, strongest first (best RSSI per SSID),
// then the ones not seen, in stored order. Fills order[0..nNets) with indexes into nets.
inline void tryOrder(const Net *nets, int nNets, const char *const *scanSsid, const int32_t *scanRssi, int nScan, int *order)
{
    int32_t best[MAX_NETS];
    bool seen[MAX_NETS];
    for (int i = 0; i < nNets; i++) {
        seen[i] = false;
        best[i] = INT32_MIN;
        for (int s = 0; s < nScan; s++) {
            if (scanSsid[s] && strcmp(scanSsid[s], nets[i].ssid) == 0) {
                seen[i] = true;
                if (scanRssi[s] > best[i])
                    best[i] = scanRssi[s];
            }
        }
    }
    int k = 0;
    for (int i = 0; i < nNets; i++)
        if (seen[i])
            order[k++] = i;
    for (int a = 1; a < k; a++) { // insertion sort, strongest first; equal RSSI keeps stored order
        const int v = order[a];
        int b = a - 1;
        while (b >= 0 && best[order[b]] < best[v]) {
            order[b + 1] = order[b];
            b--;
        }
        order[b + 1] = v;
    }
    for (int i = 0; i < nNets; i++)
        if (!seen[i])
            order[k++] = i;
}

// Bluetooth boot: true once the phone has been disconnected for lostMs (counted from boot if it never connects).
class BtWatch
{
  public:
    bool update(uint32_t nowMs, bool phoneConnected, uint32_t lostMs)
    {
        if (phoneConnected || !armed) {
            sinceMs = nowMs;
            armed = true;
            return false;
        }
        return elapsed(nowMs, sinceMs, lostMs);
    }

  private:
    uint32_t sinceMs = 0;
    bool armed = false;
};

// Wi-Fi boot: move to the next network when one gives no internet for netMs, and ask for a
// Bluetooth check (reboot) checkMs after boot, whether or not the internet is working.
class WifiPicker
{
  public:
    enum Action { NONE, CONNECT, CHECK_PHONE };

    void begin(uint32_t nowMs, int nCandidates, uint32_t netMs, uint32_t checkMs)
    {
        bootMs = attemptMs = lastOkMs = nowMs;
        n = nCandidates;
        pos = 0;
        ok = false;
        this->netMs = netMs;
        this->checkMs = checkMs;
    }

    Action update(uint32_t nowMs, bool internetOk)
    {
        if (elapsed(nowMs, bootMs, checkMs))
            return CHECK_PHONE;
        if (n <= 0)
            return NONE;
        if (internetOk) {
            ok = true;
            lastOkMs = nowMs;
            return NONE;
        }
        if (!elapsed(nowMs, ok ? lastOkMs : attemptMs, netMs))
            return NONE;
        pos = (pos + 1) % n;
        attemptMs = nowMs;
        ok = false;
        return CONNECT;
    }

    int current() const { return pos; }
    bool confirmed() const { return ok; }

  private:
    uint32_t bootMs = 0, attemptMs = 0, lastOkMs = 0, netMs = 0, checkMs = 0;
    int n = 0, pos = 0;
    bool ok = false;
};

} // namespace wifibtfirst
