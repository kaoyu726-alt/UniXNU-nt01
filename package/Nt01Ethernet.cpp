// SPDX-License-Identifier: BSD-2-Clause-Patent
#ifndef NT01_WIFI_TX_HOST_TEST
// macOS: the board's network interface en0, an IOEthernetController of the original IONetworkingFamily (SDK headers; the build
// checks its vtable against the collection's, net-ether-<build>.json). Its address is the WiFi radio's (WifiProbe.cpp: made from
// /chosen/unique-chip-id), and it carries the WiFi module's frames (WifiNet.cpp, macOS: nt01_ethernet_wifi_attach): the stack's
// frames go to the module's transmit queue, received ones enter the interface's ifnet, the link follows the module's join. Before
// the module attaches, frames are dropped and the link is reported up while the interface is enabled.
//
// The system takes en0 for a Wi-Fi interface the way it does on a Mac, where the Wi-Fi driver's Skywalk interface has an
// IOEthernetController below it that carries the property IOClassNameOverride = "IO80211Controller" (IOKit.framework's
// IOObjectConformsTo reads it; SystemConfiguration classifies the interface by that test). The wireless framework finds the
// interface's service by the property IOInterfaceName and, where that service opens no user client, sends its Apple80211
// requests as ioctls on the interface: Nt01WifiInterface, the family's IOEthernetInterface with those two requests, passes them
// to the module's handler (WifiNet.cpp).
//
// Why macOS needs it before the radio: IOTimeSyncFamily makes the TimeSync clock identifier from the MAC of an IOEthernetInterface or
// IO80211Interface; without one clocksyncd never gets a clock, and WindowServer (QuartzCore's TimeSync clock) waits on clocksyncd.
// The WiFi module's own registry classes (WifiNet.cpp) are named like IONetworkingFamily's and cannot register next to them.
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <libkern/c++/OSMetaClass.h>
#include <libkern/OSAtomic.h>
#include <libkern/OSKextLib.h>
#include <pexpert/pexpert.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <sys/errno.h>
#include <sys/systm.h>
#include <net/kpi_interface.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include "WifiAwdlIoucRing.h"
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wdeprecated-anon-enum-enum-conversion"   // the family's headers mix anonymous enums
#define __PRIVATE_SPI__   // the shipped family uses IONetworkController's reserved slots 2-5 (outputStart ... networkInterfaceNotification)
#include <IOKit/network/IOEthernetController.h>
#include <IOKit/network/IOEthernetInterface.h>
#include <IOKit/network/IONetworkMedium.h>
#include <IOKit/network/IOOutputQueue.h>   // kIOReturnOutputDropped
#pragma clang diagnostic pop

// The subclasses below are allocated with the sizes these headers give; the build passes the collection's.
static_assert(sizeof(IOEthernetController) == NT01_ETHERNET_CONTROLLER_SIZE, "IOEthernetController as the collection has it");
static_assert(sizeof(IOEthernetInterface) == NT01_ETHERNET_INTERFACE_SIZE, "IOEthernetInterface as the collection has it");

extern kmod_info_t g_kernel_kmod_info;
extern "C" void nt01_ethernet_static_init(void) __asm__("__GLOBAL__sub_I_Nt01Ethernet.cpp");
// Result of the probe: 0 not run, 1 started, negative: the step that failed.
extern "C" volatile int nt01_ethernet_state = 0;
extern "C" void nt01_wifi_awdl_radio_power(int on);
// Test 25 Wi-Fi user-client/ioctl/attach telemetry (read by HUD & kern.nt01_wifi_diag).
// [0] attached, [1] open_ok, [2] open_fail, [3] last_open_rc, [4] uc_calls, [5] ioctl_calls,
// [6] not_priv, [7] last_uc_type, [8] last_uc_rc, [9] last_ioctl_type, [10] last_ioctl_rc, [11] ifnet_attached
extern "C" volatile uint32_t nt01_wifi_uc_stats[12] = {};
// The WiFi module's transmit function (consumes the frame; WifiNet.cpp), its Apple80211 request handler (an errno) and its link
// state, once it attached.
static int (*volatile gWifiOutput)(mbuf_t);
static int (*volatile gWifiRequest)(unsigned long, void *);
static int (*volatile gWifiKernelRequest)(unsigned long, void *, void *, uint32_t);
static volatile bool gWifiLink;
static int (*volatile gAwdlOutput)(mbuf_t);
static int (*volatile gAwdlRequest)(unsigned long, void *);
static int (*volatile gAwdlKernelRequest)(unsigned long, void *, void *, uint32_t);
static volatile bool gAwdlLink;
static volatile bool gAwdlEnabled;

#define NT01_SIOCSA80211 0x802869c8UL   // _IOW('i', 200, struct apple80211req)
#define NT01_SIOCGA80211 0xc02869c9UL   // _IOWR('i', 201, struct apple80211req)
#define NT01_A80211_IOC_CARD_CAPS         12
#define NT01_A80211_IOC_VIRTUAL_IF_CREATE 94
#define NT01_A80211_IOC_VIRTUAL_IF_DELETE 95
#define NT01_A80211_IOC_GATEWAY_ADDRESS   450
#define NT01_A80211_VIRT_ROLE_AWDL        6u
#define NT01_A80211_CAPS_EXT_BYTES        23u

// XNU extended interface flags (bsd/net/if_private.h) required on awdl0 so
// mDNSResponder recognizes IFEF_AWDL and enables AWDL discovery/Bonjour via
// wifip2pd. IFEF_AWDL_MASK mandates the first four bits together
// (bsd/net/kpi_interface.c: ifnet_awdl_check_eflags); IFEF_NOACKPRI matches
// stock macOS awdl0. Do not enable Skywalk native or txstart flags on this
// IOEthernetController (outputPacket path).
static constexpr uint32_t kNt01IfefLocalnetPrivate = 0x00020000u;
static constexpr uint32_t kNt01IfefIpv6Nd6Alt      = 0x00040000u;
static constexpr uint32_t kNt01IfefRestrictedRecv  = 0x00080000u;
static constexpr uint32_t kNt01IfefAwdl            = 0x00100000u;
static constexpr uint32_t kNt01IfefNoAckPri        = 0x00200000u;
#ifdef IFEF_LOCALNET_PRIVATE
static_assert(kNt01IfefLocalnetPrivate == static_cast<uint32_t>(IFEF_LOCALNET_PRIVATE), "IFEF_LOCALNET_PRIVATE");
#endif
#ifdef IFEF_IPV6_ND6ALT
static_assert(kNt01IfefIpv6Nd6Alt == static_cast<uint32_t>(IFEF_IPV6_ND6ALT), "IFEF_IPV6_ND6ALT");
#endif
#ifdef IFEF_RESTRICTED_RECV
static_assert(kNt01IfefRestrictedRecv == static_cast<uint32_t>(IFEF_RESTRICTED_RECV), "IFEF_RESTRICTED_RECV");
#endif
#ifdef IFEF_AWDL
static_assert(kNt01IfefAwdl == static_cast<uint32_t>(IFEF_AWDL), "IFEF_AWDL");
#endif
#ifdef IFEF_NOACKPRI
static_assert(kNt01IfefNoAckPri == static_cast<uint32_t>(IFEF_NOACKPRI), "IFEF_NOACKPRI");
#endif

static_assert(sizeof(nt01_awdl_iouc_event_meta) == 0x30u, "IO80211 event pipe metadata header size");
static_assert(sizeof(nt01_awdl_iouc_ring_state) == 8u, "IO80211 event pipe ring state size");

class Nt01WifiUserClient;
static IOLock *gAwdlEventPipeLock = nullptr;
static Nt01WifiUserClient *gAwdlEventPipeClients = nullptr;

static IOLock *awdlEventPipeLock() {
    IOLock *lock = gAwdlEventPipeLock;
    if (!lock) {
        IOLock *created = IOLockAlloc();
        if (created && !OSCompareAndSwapPtr(nullptr, created, &gAwdlEventPipeLock)) {
            IOLockFree(created);
        }
        lock = gAwdlEventPipeLock;
    }
    return lock;
}

struct nt01_apple80211req_wire {
    char req_if_name[16];
    int32_t req_type;
    int32_t req_val;
    uint32_t req_len;
    uint32_t req_kernel;
    user_addr_t req_data;
};
static_assert(sizeof(nt01_apple80211req_wire) == 40 &&
              __builtin_offsetof(nt01_apple80211req_wire, req_data) == 32,
              "apple80211req wire layout");

namespace {

// The WiFi radio's address, as WifiProbe.cpp's boardMac makes it: FNV-1a of /chosen/unique-chip-id, locally administered, unicast.
bool radioAddress(uint8_t m[6]) {
    IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane);
    OSData *id = chosen ? OSDynamicCast(OSData, chosen->getProperty("unique-chip-id")) : nullptr;
    uint64_t seed = 0;
    if (id && id->getLength() >= sizeof seed) memcpy(&seed, id->getBytesNoCopy(), sizeof seed);
    OSSafeReleaseNULL(chosen);
    if (!seed) return false;
    uint64_t h = 0xcbf29ce484222325ull;
    for (unsigned i = 0; i < 8; ++i) h = (h ^ ((seed >> (8 * i)) & 0xff)) * 0x100000001b3ull;
    for (unsigned i = 0; i < 6; ++i) m[i] = (uint8_t)(h >> (8 * i));
    m[0] = (uint8_t)((m[0] & 0xfe) | 0x02);
    return true;
}

}  // namespace

// The wireless framework's connection to the interface (IOServiceOpen type 0), the transport it uses before it falls back to ioctls;
// only this one returns the request's own result, which the framework's scan needs to find the end of the result list. Methods, as
// the framework calls them (IOConnectCallStructMethod):
//   0  an Apple80211 request: input {request code, data length, data[0x3c00], the 40-byte request}, output the request's data
//      (4 bytes holding the value for a request without data); the result is the request's errno. The framework fills the
//      request's name, type and value only: the length of a set's data is the data length in front, that of a get's answer the
//      output's size.
//   1  one byte: requests go through this connection
//   2  async registration: saves OSAsyncReference64 for awdl0 event pipe wakeups
//   3  initialize awdl0 shared-memory event pipe (ringBuffer + ringState)
//   4  halt awdl0 event pipe and release async notification port
//   5  one byte: events come through this connection's event pipe (0 on en0 -> KEV socket; 1 on awdl0 -> IOUC pipe)
//   7  one byte: the driver is a DriverKit one (no)
// A set needs the administrator privilege, as the wireless daemon has.
// The original sandbox profiles of the wireless daemons allow the class IO80211APIUserClient only (IO80211Family's, which is in the
// collection, so the name cannot be taken here); the interface names those daemons in NativeSandboxGrantProcess, the kernel's grant
// in place of the profile's verdict (IOUserClient.cpp, native_sandbox_grant).
class Nt01WifiUserClient : public IOUserClient {
    OSDeclareDefaultStructors(Nt01WifiUserClient)
    enum { kInputSize = 0x3c30, kRequestAt = 0x3c08, kDataAt = 8, kDataMax = 0x3c00 };
    bool administrator = false;
    bool isAwdl = false;
    IOBufferMemoryDescriptor *eventRingBuffer = nullptr;
    IOBufferMemoryDescriptor *eventRingState = nullptr;
    OSAsyncReference64 eventAsyncRef = {};
    bool eventHaveAsyncRef = false;
    bool eventPipeRegistered = false;
    uint16_t eventSeq = 0;
    Nt01WifiUserClient *eventPipeNext = nullptr;
public:
    void setIsAwdl(bool value) { isAwdl = value; }
    bool initWithTask(task_t owningTask, void *securityID, UInt32 type) override {
        if (!IOUserClient::initWithTask(owningTask, securityID, type)) return false;
        administrator = clientHasPrivilege(securityID, kIOClientPrivilegeAdministrator) == kIOReturnSuccess;
        return true;
    }
    void haltEventPipe() {
        OSAsyncReference64 oldRef = {};
        bool releaseOld = false;
        IOLock *lock = gAwdlEventPipeLock;
        if (lock) {
            IOLockLock(lock);
            if (eventPipeRegistered) {
                for (Nt01WifiUserClient **cur = &gAwdlEventPipeClients; *cur; cur = &(*cur)->eventPipeNext) {
                    if (*cur == this) {
                        *cur = eventPipeNext;
                        break;
                    }
                }
                eventPipeNext = nullptr;
                eventPipeRegistered = false;
            }
            if (eventHaveAsyncRef) {
                memcpy(oldRef, eventAsyncRef, sizeof(oldRef));
                memset(eventAsyncRef, 0, sizeof(eventAsyncRef));
                eventHaveAsyncRef = false;
                releaseOld = true;
            }
            IOLockUnlock(lock);
        }
        if (releaseOld) releaseAsyncReference64(oldRef);
    }
    IOReturn initEventPipe() {
        if (!isAwdl) return kIOReturnUnsupported;
        IOLock *lock = awdlEventPipeLock();
        if (!lock) return kIOReturnNoMemory;
        IOBufferMemoryDescriptor *ring = nullptr;
        IOBufferMemoryDescriptor *state = nullptr;
        IOLockLock(lock);
        const bool needAlloc = !eventRingBuffer || !eventRingState;
        IOLockUnlock(lock);
        if (needAlloc) {
            const IOOptionBits memOpts = static_cast<IOOptionBits>(kIODirectionInOut) |
                                         static_cast<IOOptionBits>(kIOMemoryKernelUserShared);
            ring = IOBufferMemoryDescriptor::inTaskWithOptions(
                kernel_task, memOpts, NT01_AWDL_IOUC_RING_BYTES, page_size);
            state = IOBufferMemoryDescriptor::inTaskWithOptions(
                kernel_task, memOpts, NT01_AWDL_IOUC_STATE_BYTES, page_size);
            if (!ring || !state) {
                OSSafeReleaseNULL(ring);
                OSSafeReleaseNULL(state);
                return kIOReturnNoMemory;
            }
        }
        IOLockLock(lock);
        if (!eventRingBuffer && ring) {
            eventRingBuffer = ring;
            ring = nullptr;
        }
        if (!eventRingState && state) {
            eventRingState = state;
            state = nullptr;
        }
        if (eventRingBuffer) memset(eventRingBuffer->getBytesNoCopy(), 0, eventRingBuffer->getLength());
        if (eventRingState) memset(eventRingState->getBytesNoCopy(), 0, eventRingState->getLength());
        eventSeq = 0;
        if (!eventPipeRegistered) {
            eventPipeNext = gAwdlEventPipeClients;
            gAwdlEventPipeClients = this;
            eventPipeRegistered = true;
        }
        IOLockUnlock(lock);
        OSSafeReleaseNULL(ring);
        OSSafeReleaseNULL(state);
        return kIOReturnSuccess;
    }
    IOReturn registerEventAsync(IOExternalMethodArguments *args) {
        if (!isAwdl) return kIOReturnUnsupported;
        if (!args || !args->asyncReference || args->asyncWakePort == MACH_PORT_NULL) return kIOReturnBadArgument;
        IOLock *lock = awdlEventPipeLock();
        if (!lock) return kIOReturnNoMemory;
        OSAsyncReference64 nextRef = {};
        const uint32_t count = args->asyncReferenceCount < kOSAsyncRef64Count ? args->asyncReferenceCount : kOSAsyncRef64Count;
        memcpy(nextRef, args->asyncReference, count * sizeof(io_user_reference_t));
        OSAsyncReference64 oldRef = {};
        bool releaseOld = false;
        IOLockLock(lock);
        if (eventHaveAsyncRef) {
            memcpy(oldRef, eventAsyncRef, sizeof(oldRef));
            releaseOld = true;
        }
        memcpy(eventAsyncRef, nextRef, sizeof(eventAsyncRef));
        eventHaveAsyncRef = true;
        if (!eventPipeRegistered && eventRingBuffer && eventRingState) {
            eventPipeNext = gAwdlEventPipeClients;
            gAwdlEventPipeClients = this;
            eventPipeRegistered = true;
        }
        IOLockUnlock(lock);
        if (releaseOld) releaseAsyncReference64(oldRef);
        return kIOReturnSuccess;
    }
    void pushAwdlEventLocked(uint32_t code, const void *payload, size_t length, uint64_t sec, uint64_t usec) {
        if (!eventRingBuffer || !eventRingState) return;
        uint8_t *ring = static_cast<uint8_t *>(eventRingBuffer->getBytesNoCopy());
        auto *state = static_cast<volatile nt01_awdl_iouc_ring_state *>(eventRingState->getBytesNoCopy());
        if (!ring || !state) return;
        if (nt01_awdl_iouc_ring_write(ring, static_cast<uint32_t>(eventRingBuffer->getLength()),
                                       state, &eventSeq, code, "awdl0", payload, length, sec, usec) &&
            eventHaveAsyncRef) {
            sendAsyncResult64WithOptions(eventAsyncRef, kIOReturnSuccess, nullptr, 0, kIOUserNotifyOptionCanDrop);
        }
    }
    Nt01WifiUserClient *nextEventPipeClient() const { return eventPipeNext; }
    IOReturn clientMemoryForType(UInt32 type, IOOptionBits *options, IOMemoryDescriptor **memory) override {
        if (!isAwdl || !options || !memory) return kIOReturnUnsupported;
        IOLock *lock = gAwdlEventPipeLock;
        if (!lock) return kIOReturnNotReady;
        IOReturn rc = kIOReturnBadArgument;
        IOLockLock(lock);
        if (type == 1 && eventRingBuffer) {
            *options = kIOMapReadOnly;
            eventRingBuffer->retain();
            *memory = eventRingBuffer;
            rc = kIOReturnSuccess;
        } else if (type == 2 && eventRingState) {
            *options = 0;
            eventRingState->retain();
            *memory = eventRingState;
            rc = kIOReturnSuccess;
        }
        IOLockUnlock(lock);
        return rc;
    }
    IOReturn clientClose() override {
        haltEventPipe();
        terminate();
        return kIOReturnSuccess;
    }
    void free() override {
        haltEventPipe();
        OSSafeReleaseNULL(eventRingBuffer);
        OSSafeReleaseNULL(eventRingState);
        IOUserClient::free();
    }
    static IOReturn answerByte(IOExternalMethodArguments *args, uint8_t value) {
        if (!args->structureOutput || args->structureOutputSize < 1) return kIOReturnBadArgument;
        *static_cast<uint8_t *>(args->structureOutput) = value;
        args->structureOutputSize = 1;
        return kIOReturnSuccess;
    }
    IOReturn request(IOExternalMethodArguments *args) {
        int (*handler)(unsigned long, void *, void *, uint32_t) = isAwdl ? gAwdlKernelRequest : gWifiKernelRequest;
        if (!handler) return ENXIO;
        uint8_t *input = static_cast<uint8_t *>(IOMallocData(kInputSize));
        if (!input) return kIOReturnNoMemory;
        IOReturn result = kIOReturnBadArgument;
        bool have = false;
        if (IOMemoryDescriptor *in = args->structureInputDescriptor) {
            // The caller's pages are wired for the copy (readBytes of an unprepared descriptor panics).
            if (in->getLength() == kInputSize && in->prepare() == kIOReturnSuccess) {
                have = in->readBytes(0, input, kInputSize) == kInputSize;
                in->complete();
            }
        } else if (args->structureInput && args->structureInputSize == kInputSize) {
            memcpy(input, args->structureInput, kInputSize); have = true;
        }
        if (have) {
            uint32_t code, sent, length;
            memcpy(&code, input, 4); memcpy(&sent, input + 4, 4); memcpy(&length, input + kRequestAt + 24, 4);
            const bool set = code == NT01_SIOCSA80211;
            // The request's own length field is not filled. A set's payload has the length sent in front of it; a get with a
            // caller buffer passes sent = req_len (1..kDataMax, including <= 4 B buffers like 3 B COUNTRY_CODE and 4 B
            // CONNECTION_ID) and room = req_len, while a scalar req_val get leaves sent = 0 and room = 4.
            const uint32_t room = args->structureOutputDescriptor ? args->structureOutputDescriptorSize : args->structureOutputSize;
            if (!length) {
                if (set) length = sent;
                else if (sent) length = sent < room ? sent : room;
                else if (room > 4) length = room < kDataMax ? room : static_cast<uint32_t>(kDataMax);
                memcpy(input + kRequestAt + 24, &length, 4);
            }
            if ((set || code == NT01_SIOCGA80211) && length <= kDataMax && sent <= kDataMax) {
                int32_t reqType = 0;
                memcpy(&reqType, input + kRequestAt + 16, 4);
                if (!isAwdl) {
                    __atomic_fetch_add(&nt01_wifi_uc_stats[4], 1u, __ATOMIC_RELAXED);
                    __atomic_store_n(&nt01_wifi_uc_stats[7],
                                     (set ? 0x80000000u : 0u) | (static_cast<uint32_t>(reqType) & 0xffffu),
                                     __ATOMIC_RELAXED);
                }
                if (set && !administrator) {
                    result = kIOReturnNotPrivileged;
                    if (!isAwdl) __atomic_fetch_add(&nt01_wifi_uc_stats[6], 1u, __ATOMIC_RELAXED);
                } else {
                    if (sent < length) memset(input + kDataAt + sent, 0, length - sent);   // what the caller did not send is zero
                    // When boot-arg awdl=1 is active, en0 advertises APPLE80211_CAP_AWDL (bit 32) and
                    // answers VIRTUAL_IF_CREATE/DELETE so wifip2pd discovers the pre-attached awdl0
                    // interface without modifying WifiNet.cpp or affecting awdl=0 boots.
                    if (!isAwdl && gAwdlEnabled && set && reqType == NT01_A80211_IOC_VIRTUAL_IF_CREATE) {
                        uint32_t role = 0;
                        if (length >= 16) memcpy(&role, input + kDataAt + 12, 4);
                        else memcpy(&role, input + kRequestAt + 20, 4);
                        result = (role == NT01_A80211_VIRT_ROLE_AWDL) ? 0 : EOPNOTSUPP;
                    } else if (!isAwdl && gAwdlEnabled && set &&
                               (reqType == NT01_A80211_IOC_VIRTUAL_IF_DELETE ||
                                reqType == NT01_A80211_IOC_GATEWAY_ADDRESS)) {
                        result = 0;
                    } else {
                        result = static_cast<IOReturn>(handler(code, input + kRequestAt, input + kDataAt, length));
                        if (!result && !set && !isAwdl && gAwdlEnabled && reqType == NT01_A80211_IOC_CARD_CAPS) {
                            uint32_t capsLen = 0;
                            memcpy(&capsLen, input + kRequestAt + 24, 4);
                            if (capsLen > kDataMax) capsLen = kDataMax;
                            if (capsLen < NT01_A80211_CAPS_EXT_BYTES && room >= NT01_A80211_CAPS_EXT_BYTES) {
                                memset(input + kDataAt + capsLen, 0, NT01_A80211_CAPS_EXT_BYTES - capsLen);
                                capsLen = NT01_A80211_CAPS_EXT_BYTES;
                                memcpy(input + kRequestAt + 24, &capsLen, 4);
                            }
                            if (capsLen >= 5) input[kDataAt + 4] |= 0x01u;                      // bit 32: APPLE80211_CAP_AWDL
                            if (capsLen >= 10) input[kDataAt + 9] &= static_cast<uint8_t>(~0x01u); // bit 72: NAN stays off
                        }
                    }
                    if (!result && !set) {
                        uint32_t value; memcpy(&value, input + kRequestAt + 20, 4);
                        memcpy(&length, input + kRequestAt + 24, 4);
                        if (length > kDataMax) length = kDataMax;
                        const void *from = length ? static_cast<const void *>(input + kDataAt) : &value;
                        const uint32_t bytes = length ? length : 4;
                        if (IOMemoryDescriptor *out = args->structureOutputDescriptor) {
                            const uint32_t n = bytes < args->structureOutputDescriptorSize ? bytes : args->structureOutputDescriptorSize;
                            if (out->prepare() != kIOReturnSuccess) result = kIOReturnVMError;
                            else {
                                if (out->writeBytes(0, from, n) != n) result = kIOReturnVMError;
                                else args->structureOutputDescriptorSize = n;
                                out->complete();
                            }
                        } else if (args->structureOutput) {
                            const uint32_t n = bytes < args->structureOutputSize ? bytes : args->structureOutputSize;
                            memcpy(args->structureOutput, from, n); args->structureOutputSize = n;
                        }
                    }
                }
            }
        }
        if (!isAwdl) {
            __atomic_store_n(&nt01_wifi_uc_stats[8], static_cast<uint32_t>(result), __ATOMIC_RELEASE);
        }
        IOFreeData(input, kInputSize);
        return result;
    }
    IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args, IOExternalMethodDispatch *, OSObject *, void *) override {
        switch (selector) {
        case 0: return request(args);
        case 1: return answerByte(args, 1);
        case 2: return registerEventAsync(args);
        case 3: return initEventPipe();
        case 4:
            if (!isAwdl) return kIOReturnUnsupported;
            haltEventPipe();
            return kIOReturnSuccess;
        case 5: return answerByte(args, isAwdl ? 1 : 0);
        case 7: return answerByte(args, 0);
        default: return kIOReturnUnsupported;
        }
    }
};

OSDefineMetaClassAndStructors(Nt01WifiUserClient, IOUserClient)

class Nt01WifiInterface : public IOEthernetInterface {
    OSDeclareDefaultStructors(Nt01WifiInterface)
public:
    bool isAwdl = false;
    const char *getNamePrefix() const override { return isAwdl ? "awdl" : "en"; }
    // The interface's ioctls arrive here (IONetworkInterface's if_ioctl: arg0 the ifnet, arg1 the request). Before the module
    // attached there is no radio to ask: ENXIO, as for a device that is not there.
    SInt32 performCommand(IONetworkController *controller, unsigned long cmd, void *arg0, void *arg1) override {
        if (cmd == NT01_SIOCSA80211 || cmd == NT01_SIOCGA80211) {
            int (*request)(unsigned long, void *) = isAwdl ? gAwdlRequest : gWifiRequest;
            if (!request || !arg1) return ENXIO;
            SInt32 ioctlRc = 0;
            if (!isAwdl && gAwdlEnabled) {
                nt01_apple80211req_wire *rq = static_cast<nt01_apple80211req_wire *>(arg1);
                if (cmd == NT01_SIOCSA80211 && rq->req_type == NT01_A80211_IOC_VIRTUAL_IF_CREATE) {
                    uint32_t role = static_cast<uint32_t>(rq->req_val);
                    if (rq->req_data && rq->req_len >= 16) {
                        if (copyin(rq->req_data + 12, &role, sizeof role) != 0) {
                            ioctlRc = EFAULT;
                        } else {
                            ioctlRc = (role == NT01_A80211_VIRT_ROLE_AWDL) ? 0 : EOPNOTSUPP;
                        }
                    } else {
                        ioctlRc = (role == NT01_A80211_VIRT_ROLE_AWDL) ? 0 : EOPNOTSUPP;
                    }
                    __atomic_fetch_add(&nt01_wifi_uc_stats[5], 1u, __ATOMIC_RELAXED);
                    __atomic_store_n(&nt01_wifi_uc_stats[9],
                                     (cmd == NT01_SIOCSA80211 ? 0x80000000u : 0u) | (static_cast<uint32_t>(rq->req_type) & 0xffffu),
                                     __ATOMIC_RELAXED);
                    __atomic_store_n(&nt01_wifi_uc_stats[10], static_cast<uint32_t>(ioctlRc), __ATOMIC_RELEASE);
                    return ioctlRc;
                }
                if (cmd == NT01_SIOCSA80211 &&
                    (rq->req_type == NT01_A80211_IOC_VIRTUAL_IF_DELETE ||
                     rq->req_type == NT01_A80211_IOC_GATEWAY_ADDRESS)) {
                    __atomic_fetch_add(&nt01_wifi_uc_stats[5], 1u, __ATOMIC_RELAXED);
                    __atomic_store_n(&nt01_wifi_uc_stats[9],
                                     0x80000000u | (static_cast<uint32_t>(rq->req_type) & 0xffffu),
                                     __ATOMIC_RELAXED);
                    __atomic_store_n(&nt01_wifi_uc_stats[10], 0u, __ATOMIC_RELEASE);
                    return 0;
                }
                if (cmd == NT01_SIOCGA80211 && rq->req_type == NT01_A80211_IOC_CARD_CAPS) {
                    const uint32_t userCap = rq->req_len;
                    ioctlRc = request(cmd, arg1);
                    if (ioctlRc == 0 && rq->req_data && userCap >= 5) {
                        uint8_t caps[NT01_A80211_CAPS_EXT_BYTES] = {};
                        const uint32_t have = rq->req_len < sizeof caps ? rq->req_len : static_cast<uint32_t>(sizeof caps);
                        const uint32_t want = userCap >= sizeof caps ? static_cast<uint32_t>(sizeof caps)
                                                                     : (have < userCap ? have : userCap);
                        if (have > 0 && copyin(rq->req_data, caps, have) == 0) {
                            caps[4] |= 0x01u;
                            caps[9] &= static_cast<uint8_t>(~0x01u);
                            if (copyout(caps, rq->req_data, want) == 0) rq->req_len = want;
                        }
                    }
                    __atomic_fetch_add(&nt01_wifi_uc_stats[5], 1u, __ATOMIC_RELAXED);
                    __atomic_store_n(&nt01_wifi_uc_stats[9], static_cast<uint32_t>(rq->req_type) & 0xffffu, __ATOMIC_RELAXED);
                    __atomic_store_n(&nt01_wifi_uc_stats[10], static_cast<uint32_t>(ioctlRc), __ATOMIC_RELEASE);
                    return ioctlRc;
                }
            }
            ioctlRc = request(cmd, arg1);
            if (!isAwdl) {
                const nt01_apple80211req_wire *rq = static_cast<const nt01_apple80211req_wire *>(arg1);
                __atomic_fetch_add(&nt01_wifi_uc_stats[5], 1u, __ATOMIC_RELAXED);
                __atomic_store_n(&nt01_wifi_uc_stats[9],
                                 (cmd == NT01_SIOCSA80211 ? 0x80000000u : 0u) | (static_cast<uint32_t>(rq->req_type) & 0xffffu),
                                 __ATOMIC_RELAXED);
                __atomic_store_n(&nt01_wifi_uc_stats[10], static_cast<uint32_t>(ioctlRc), __ATOMIC_RELEASE);
            }
            return ioctlRc;
        }
        return IOEthernetInterface::performCommand(controller, cmd, arg0, arg1);
    }
    // Type 0 is the wireless framework's connection; the family's own types stay the family's.
    IOReturn newUserClient(task_t owningTask, void *securityID, UInt32 type, IOUserClient **handler) override {
        if (type != 0) return IOEthernetInterface::newUserClient(owningTask, securityID, type, handler);
        if (!(isAwdl ? gAwdlKernelRequest : gWifiKernelRequest)) {
            if (!isAwdl) {
                __atomic_fetch_add(&nt01_wifi_uc_stats[2], 1u, __ATOMIC_RELAXED);
                __atomic_store_n(&nt01_wifi_uc_stats[3], static_cast<uint32_t>(kIOReturnNotReady), __ATOMIC_RELEASE);
            }
            return kIOReturnNotReady;
        }
        Nt01WifiUserClient *client = OSTypeAlloc(Nt01WifiUserClient);
        if (!client || !client->initWithTask(owningTask, securityID, type)) {
            OSSafeReleaseNULL(client);
            if (!isAwdl) {
                __atomic_fetch_add(&nt01_wifi_uc_stats[2], 1u, __ATOMIC_RELAXED);
                __atomic_store_n(&nt01_wifi_uc_stats[3], static_cast<uint32_t>(kIOReturnNoMemory), __ATOMIC_RELEASE);
            }
            return kIOReturnNoMemory;
        }
        client->setIsAwdl(isAwdl);
        if (!client->attach(this)) {
            client->release();
            if (!isAwdl) {
                __atomic_fetch_add(&nt01_wifi_uc_stats[2], 1u, __ATOMIC_RELAXED);
                __atomic_store_n(&nt01_wifi_uc_stats[3], static_cast<uint32_t>(kIOReturnError), __ATOMIC_RELEASE);
            }
            return kIOReturnError;
        }
        if (!client->start(this)) {
            client->detach(this);
            client->release();
            if (!isAwdl) {
                __atomic_fetch_add(&nt01_wifi_uc_stats[2], 1u, __ATOMIC_RELAXED);
                __atomic_store_n(&nt01_wifi_uc_stats[3], static_cast<uint32_t>(kIOReturnError), __ATOMIC_RELEASE);
            }
            return kIOReturnError;
        }
        *handler = client;
        if (!isAwdl) {
            __atomic_fetch_add(&nt01_wifi_uc_stats[1], 1u, __ATOMIC_RELAXED);
            __atomic_store_n(&nt01_wifi_uc_stats[3], 0u, __ATOMIC_RELEASE);
        }
        return kIOReturnSuccess;
    }
    // The interface's subfamily is Wi-Fi (the wireless framework lists the Ethernet-family interfaces whose SIOCGIFTYPE answer
    // says so); the family takes it between init and the attach. Named once the network stack attached it: the framework
    // looks the service up by that property.
    IOReturn attachToDataLinkLayer(IOOptionBits options, void *parameter) override {
        setInterfaceSubType(IFNET_SUBFAMILY_WIFI);
        const IOReturn result = IOEthernetInterface::attachToDataLinkLayer(options, parameter);
        if (result == kIOReturnSuccess) {
            char name[16];
            snprintf(name, sizeof name, "%s%u", getNamePrefix(), getUnitNumber());
            setProperty("IOInterfaceName", name);
            if (!isAwdl) {
                __atomic_store_n(&nt01_wifi_uc_stats[11], 1u, __ATOMIC_RELEASE);
            } else {
                constexpr uint32_t kAwdlEflags =
                    kNt01IfefLocalnetPrivate | kNt01IfefIpv6Nd6Alt |
                    kNt01IfefRestrictedRecv | kNt01IfefAwdl | kNt01IfefNoAckPri;
                static_assert(kAwdlEflags == 0x003e0000u, "AWDL eflags mask");
                ifnet_t ifp = getIfnet();
                if (!ifp) {
                    IOLog("Nt01Ethernet: %s getIfnet() returned null\n", name);
                } else {
                    const errno_t err = ifnet_set_eflags(ifp, kAwdlEflags, kAwdlEflags);
                    if (err != 0) {
                        IOLog("Nt01Ethernet: %s ifnet_set_eflags(0x%08x) failed (%d)\n",
                              name, static_cast<unsigned>(kAwdlEflags), static_cast<int>(err));
                    }
                }
            }
        }
        return result;
    }
};

OSDefineMetaClassAndStructors(Nt01WifiInterface, IOEthernetInterface)

class Nt01Ethernet : public IOEthernetController {
    OSDeclareDefaultStructors(Nt01Ethernet)
    IOEthernetInterface *interface = nullptr;
    const IONetworkMedium *medium = nullptr;
    uint8_t address[6] = {};
public:
    bool isAwdl = false;
    bool start(IOService *provider) override;
    void stop(IOService *provider) override;
    // The family's start waits for IOBSD unless the controller says not to; that wait needs IOResources matched, which it is not while
    // this controller, attached to IOResources, is being started there: a random boot deadlock (macOS-DroidVM 0855e2a, DroidVMEthernet).
    UInt32 getFeatures() const override { return kIONetworkFeatureNoBSDWait; }
    IONetworkInterface *createInterface() override {
        Nt01WifiInterface *made = OSTypeAlloc(Nt01WifiInterface);
        if (made) {
            made->isAwdl = isAwdl;
            if (!made->init(this)) OSSafeReleaseNULL(made);
        }
        return made;
    }
    IOReturn getHardwareAddress(IOEthernetAddress *out) override {
        if (!out) return kIOReturnBadArgument;
        memcpy(out->bytes, address, sizeof address);
        return kIOReturnSuccess;
    }
    IOReturn getChecksumSupport(UInt32 *checksumMask, UInt32 checksumFamily, bool isOutput) override {
        if (!checksumMask) return kIOReturnBadArgument;
        *checksumMask = 0;
        if (isAwdl || checksumFamily != kChecksumFamilyTCPIP) return kIOReturnUnsupported;
        uint32_t hwCsum = 1;
        PE_parse_boot_argn("wifi-hw-csum", &hwCsum, sizeof hwCsum);
        if (!hwCsum) return kIOReturnUnsupported;
        // WCN7850 verifies IPv4 + L4 checksums on RX (CHECKSUM_UNNECESSARY) and computes
        // TCP/UDP IPv4/IPv6 checksums in TCL on TX (CHECKSUM_PARTIAL). Leave 20 B IPv4 header
        // checksum in XNU on TX so non-L4 and software-fallback frames never carry zero IP sums.
        *checksumMask = isOutput
            ? static_cast<UInt32>(kChecksumTCP | kChecksumUDP | kChecksumTCPIPv6 | kChecksumUDPIPv6)
            : static_cast<UInt32>(kChecksumIP | kChecksumTCP | kChecksumUDP | kChecksumTCPIPv6 | kChecksumUDPIPv6);
        return kIOReturnSuccess;
    }
    IOReturn enable(IONetworkInterface *) override {
        enabled = true;
        if (isAwdl) nt01_wifi_awdl_radio_power(1);
        link(isAwdl ? (gAwdlOutput && gAwdlLink) : (!gWifiOutput || gWifiLink));
        return kIOReturnSuccess;
    }
    IOReturn disable(IONetworkInterface *) override {
        enabled = false;
        setLinkStatus(kIONetworkLinkValid, nullptr);
        if (isAwdl) nt01_wifi_awdl_radio_power(0);
        return kIOReturnSuccess;
    }
#endif
    // IONetworkController::createOutputQueue() is not overridden (returns NULL), so
    // IONetworkInterface::if_output returns outputPacket()'s value directly as BSD errno_t.
    // Propagate the Darwin errno from WifiNet/WifiAwdl (0, ENOBUFS, ENOMEM, EINVAL) or
    // ENOBUFS when unattached; never return kIOReturnOutputDropped (1 == Darwin EPERM),
    // which turns transient ring pressure into fatal socket EPERM / TLS handshake aborts.
    UInt32 outputPacket(mbuf_t packet, void *) override {
#ifndef NT01_WIFI_TX_HOST_TEST
        int (*output)(mbuf_t) = isAwdl ? gAwdlOutput : gWifiOutput;
#else
        int (*output)(mbuf_t) = gWifiOutput;
#endif
        if (output) return static_cast<UInt32>(output(packet));
        freePacket(packet);
        return ENOBUFS;
    }
#ifndef NT01_WIFI_TX_HOST_TEST
    uint64_t linkSpeedBps = 1000ULL * 1000 * 1000;
    void link(bool up) {
        if (up) setLinkStatus(kIONetworkLinkValid | kIONetworkLinkActive, medium, linkSpeedBps);
        else setLinkStatus(kIONetworkLinkValid, nullptr);
    }
    void updateSpeed(uint64_t bps) {
        const uint64_t clamped = bps > 1000ULL * 1000 * 1000 ? bps : 1000ULL * 1000 * 1000;
        if (clamped == linkSpeedBps) return;
        linkSpeedBps = clamped;
        if (enabled && gWifiLink) setLinkStatus(kIONetworkLinkValid | kIONetworkLinkActive, medium, linkSpeedBps);
    }
    void notifyWifiAttached() {
        IOEthernetInterface *net = interface;
        if (net) {
            net->retain();
            net->registerService();
            net->release();
        }
    }
    ifnet_t bsdIfnet() const {return interface ? interface->getIfnet() : nullptr;}
    void copyAddress(uint8_t out[6]) const { memcpy(out, address, sizeof address); }
    bool enabled = false;
    IOReturn setPromiscuousMode(bool) override { return kIOReturnSuccess; }
    IOReturn setMulticastMode(bool) override { return kIOReturnSuccess; }
    IOReturn setMulticastList(IOEthernetAddress *, UInt32) override { return kIOReturnSuccess; }
};

OSDefineMetaClassAndStructors(Nt01Ethernet, IOEthernetController)

static Nt01Ethernet *volatile gController;      // the started en0 controller (never stopped)
static Nt01Ethernet *volatile gAwdlController;  // optional awdl0 controller (boot-arg awdl=1)

bool Nt01Ethernet::start(IOService *provider)
{
    if (!radioAddress(address) || !IOEthernetController::start(provider)) return false;
    if (isAwdl) {
        // Matches Ath12kWifi nw_p2p_derive_mac(primary, 1) and WifiAwdlCore.h nt01_awdl_derive_mac().
        address[0] = static_cast<uint8_t>(((address[0] ^ 0x04u) & 0xfcu) | 0x02u);
    }
    OSDictionary *media = OSDictionary::withCapacity(1);
    // An IEEE 802.11 medium, as the interface's SIOCGIFMEDIA answer (the family answers from this dictionary).
    // Calling setSelectedMedium() populates IOSelectedMedium so SIOCGIFMEDIA returns ifm_current = IFM_IEEE80211
    // (0x80) even while the link is inactive (required by macOS 27 wifip2pd interface discovery).
    IONetworkMedium *auto1g = IONetworkMedium::medium(IOMediumType(kIOMediumIEEE80211Auto), 1000ULL * 1000 * 1000);
    bool ok = media && auto1g && IONetworkMedium::addMedium(media, auto1g) && publishMediumDictionary(media);
    medium = ok ? IONetworkMedium::getMediumWithType(getMediumDictionary(), auto1g->getType()) : nullptr;
    OSSafeReleaseNULL(auto1g);
    OSSafeReleaseNULL(media);
    if (!ok || !medium || !setSelectedMedium(medium)) return false;
    setProperty("IOBuiltin", true);
    setProperty("IOClassNameOverride", "IO80211Controller");
    if (!attachInterface(reinterpret_cast<IONetworkInterface **>(&interface), false)) return false;
    if (isAwdl) {
        interface->setProperty("IOClassNameOverride", "IO80211P2PInterface");
        interface->setProperty("IO80211VirtualInterfaceRole", "AirLink");
    } else {
        interface->setProperty("IOBuiltin", true);
        interface->setProperty("IOPrimaryInterface", true);
        interface->setProperty("IO80211InterfaceRole", "Infrastructure");
    }
    // The daemons whose profiles allow the original Wi-Fi/P2P user clients and that open this one.
    interface->setProperty("NativeSandboxGrantProcess", "airportd,sharingd,wifivelocityd,wifip2pd,rapportd");
    interface->registerService();
    return true;
}

void Nt01Ethernet::stop(IOService *provider)
{
    if (interface) {detachInterface(interface); OSSafeReleaseNULL(interface);}
    IOEthernetController::stop(provider);
}

namespace {

void worker(void *, wait_result_t)
{
    // IONetworkingFamily has no personality on this board; loading it runs its constructors before this class registers.
    const OSReturn loaded = OSKextLoadKextWithIdentifier("com.apple.iokit.IONetworkingFamily");
    if (loaded != kOSReturnSuccess && loaded != kOSKextReturnStartStopError) {nt01_ethernet_state = -1; thread_terminate(current_thread());}
    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {nt01_ethernet_state = -2; thread_terminate(current_thread());}
    nt01_ethernet_static_init();
    if (OSMetaClass::postModLoad(handle)) {nt01_ethernet_state = -3; thread_terminate(current_thread());}
    Nt01Ethernet *controller = OSTypeAlloc(Nt01Ethernet);
    IOService *parent = IOService::getResourceService();
    bool attached = false;
    if (!controller || !controller->init(nullptr) || !parent) nt01_ethernet_state = -4;
    else if (!(attached = controller->attach(parent))) nt01_ethernet_state = -5;
    else if (!controller->start(parent)) nt01_ethernet_state = -6;
    else {controller->registerService(); controller->retain(); gController = controller; nt01_ethernet_state = 1;}
    if (nt01_ethernet_state != 1) {
        if (attached) controller->detach(parent);
        IOLog("Nt01Ethernet: not started (%d)\n", nt01_ethernet_state);
    } else {
        unsigned awdl = 0;
        if (PE_parse_boot_argn("awdl", &awdl, sizeof awdl) && awdl == 1) {
            Nt01Ethernet *awdlCtrl = OSTypeAlloc(Nt01Ethernet);
            bool awdlAttached = false;
            if (awdlCtrl) awdlCtrl->isAwdl = true;
            if (awdlCtrl && awdlCtrl->init(nullptr) && (awdlAttached = awdlCtrl->attach(parent)) && awdlCtrl->start(parent)) {
                awdlCtrl->registerService();
                awdlCtrl->retain();
                gAwdlController = awdlCtrl;
                gAwdlEnabled = true;
            } else {
                if (awdlAttached) awdlCtrl->detach(parent);
                IOLog("Nt01Ethernet: awdl0 controller not started\n");
            }
            OSSafeReleaseNULL(awdlCtrl);
        }
    }
    OSSafeReleaseNULL(controller);
    thread_terminate(current_thread());
}

}  // namespace

// The WiFi module (WifiNet.cpp, macOS): its transmit function and its Apple80211 request handler, for an ioctl and for a kernel buffer;
// the link goes down until it reports a join. False without the controller.
extern "C" bool nt01_ethernet_wifi_attach(int (*output)(mbuf_t), int (*request)(unsigned long, void *),
                                           int (*kernelRequest)(unsigned long, void *, void *, uint32_t))
{
    Nt01Ethernet *controller = gController;
    if (!controller || !output) return false;
    gWifiLink = false;
    gWifiRequest = request;
    gWifiKernelRequest = kernelRequest;
    gWifiOutput = output;
    __atomic_store_n(&nt01_wifi_uc_stats[0], 1u, __ATOMIC_RELEASE);
    if (controller->enabled) controller->link(false);
    controller->notifyWifiAttached();
    return true;
}
// The module's link: up after a join, down when it is lost or left.
extern "C" void nt01_ethernet_wifi_link(bool up)
{
    gWifiLink = up;
    Nt01Ethernet *controller = gController;
    if (controller && controller->enabled) controller->link(up);
}
extern "C" void nt01_ethernet_wifi_speed(uint64_t bps)
{
    Nt01Ethernet *controller = gController;
    if (controller) controller->updateSpeed(bps);
}
// The interface's ifnet: none until the network configuration has named the interface (IONetworkStack attaches it then).
extern "C" ifnet_t nt01_ethernet_ifnet(void)
{
    Nt01Ethernet *controller = gController;
    return controller ? controller->bsdIfnet() : nullptr;
}
// Software AWDL (WifiAwdl.cpp, macOS, boot-arg awdl=1): attaches awdl0 TX/IOCTL callbacks and link state.
extern "C" bool nt01_ethernet_awdl_attach(int (*output)(mbuf_t), int (*request)(unsigned long, void *),
                                           int (*kernelRequest)(unsigned long, void *, void *, uint32_t))
{
    Nt01Ethernet *controller = gAwdlController;
    if (!controller || !output) return false;
    gAwdlLink = false;
    gAwdlRequest = request;
    gAwdlKernelRequest = kernelRequest;
    gAwdlOutput = output;
    if (controller->enabled) controller->link(false);
    return true;
}
extern "C" void nt01_ethernet_awdl_link(bool up)
{
    gAwdlLink = up;
    Nt01Ethernet *controller = gAwdlController;
    if (controller && controller->enabled) controller->link(up);
}
extern "C" ifnet_t nt01_ethernet_awdl_ifnet(void)
{
    Nt01Ethernet *controller = gAwdlController;
    return controller ? controller->bsdIfnet() : nullptr;
}
extern "C" bool nt01_ethernet_awdl_mac(uint8_t out[6])
{
    Nt01Ethernet *controller = gAwdlController;
    if (!controller || !out) return false;
    controller->copyAddress(out);
    return true;
}
extern "C" void nt01_ethernet_awdl_post_event(uint32_t code, const void *payload, size_t length)
{
    IOLock *lock = gAwdlEventPipeLock;
    if (!lock) return;
    clock_sec_t sec = 0;
    clock_usec_t usec = 0;
    clock_get_calendar_microtime(&sec, &usec);
    IOLockLock(lock);
    for (Nt01WifiUserClient *c = gAwdlEventPipeClients; c; c = c->nextEventPipeClient()) {
        c->pushAwdlEventLocked(code, payload, length, static_cast<uint64_t>(sec), static_cast<uint64_t>(usec));
    }
    IOLockUnlock(lock);
}

// The board entry (LegacyDisplayProbe.cpp's late probes), macOS only: ethernet=1.
extern "C" void nt01_ethernet_probe(void)
{
    unsigned enabled = 0;
    if (!PE_parse_boot_argn("ethernet", &enabled, sizeof enabled) || enabled != 1) return;
    thread_t thread = nullptr;
    if (kernel_thread_start(worker, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
}
#endif
