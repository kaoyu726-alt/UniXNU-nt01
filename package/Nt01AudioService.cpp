// SPDX-License-Identifier: BSD-2-Clause-Patent
// IOKit IOService + IOUserClient bridge between the NT01 speaker audio engine and
// the CoreAudio HAL plug-in (macOS 27.3 AudioServerPlugIn host process).
// Compiled via NT01_LATE_CPP_SOURCES so OSMetaClass constructors are registered
// explicitly under OSMetaClass::preModLoad/postModLoad on arm64e.
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <libkern/c++/OSMetaClass.h>
#include <mach/kmod.h>
#include <kern/thread.h>
#include "Nt01AudioAbi.h"

extern kmod_info_t g_kernel_kmod_info;
extern "C" void nt01_audio_service_static_init(void) __asm__("__GLOBAL__sub_I_Nt01AudioService.cpp");

extern "C" IOBufferMemoryDescriptor *nt01_audio_shared_mem(uint32_t type);
extern "C" int nt01_audio_uc_command(uint32_t selector, uint64_t arg);

class Nt01AudioUserClient : public IOUserClient {
    OSDeclareDefaultStructors(Nt01AudioUserClient)
public:
    IOReturn clientClose() override {
        (void)nt01_audio_uc_command(Nt01AudioSelStopOutput, 0);
        terminate();
        return kIOReturnSuccess;
    }

    IOReturn clientMemoryForType(UInt32 type, IOOptionBits *options, IOMemoryDescriptor **memory) override {
        if (!options || !memory || type > Nt01AudioMemInput) return kIOReturnBadArgument;
        IOBufferMemoryDescriptor *m = nt01_audio_shared_mem(type);
        if (!m) return kIOReturnNotReady;
        m->retain();
        *options = 0;
        *memory = m;
        return kIOReturnSuccess;
    }

    IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args,
                            IOExternalMethodDispatch *, OSObject *, void *) override {
        if (!args || args->structureInputSize != 0u) return kIOReturnBadArgument;
        uint64_t scalar = 0u;
        if (selector == Nt01AudioSelStartOutput || selector == Nt01AudioSelSetVolume) {
            if (args->scalarInputCount != 1u || !args->scalarInput) return kIOReturnBadArgument;
            scalar = args->scalarInput[0];
        } else if (selector == Nt01AudioSelStopOutput) {
            if (args->scalarInputCount > 1u) return kIOReturnBadArgument;
            scalar = (args->scalarInputCount == 1u && args->scalarInput) ? args->scalarInput[0] : 0u;
        } else {
            return kIOReturnUnsupported;
        }
        const int rc = nt01_audio_uc_command(selector, scalar);
        return rc ? kIOReturnError : kIOReturnSuccess;
    }
};

OSDefineMetaClassAndStructors(Nt01AudioUserClient, IOUserClient)

class Nt01Audio : public IOService {
    OSDeclareDefaultStructors(Nt01Audio)
public:
    bool startAudioService() {
        setProperty("IOUserClientClass", NT01_AUDIO_UC_CLASS);
        setProperty("NativeSandboxGrantProcess",
                    "coreaudiod,Core Audio Driver,DriverHelper,com.apple.audio.DriverHelper,com.apple.audio.Core-Audio-Driver-Service.helper,AudioHALProbe");
        registerService();
        return true;
    }

    IOReturn newUserClient(task_t owningTask, void *securityID, UInt32 type, IOUserClient **handler) override {
        if (!handler || type != 0u) return kIOReturnBadArgument;
        Nt01AudioUserClient *client = OSTypeAlloc(Nt01AudioUserClient);
        if (!client || !client->initWithTask(owningTask, securityID, type)) {
            OSSafeReleaseNULL(client);
            return kIOReturnNoMemory;
        }
        const bool attached = client->attach(this);
        if (!attached || !client->start(this)) {
            if (attached) client->detach(this);
            client->release();
            return kIOReturnError;
        }
        *handler = client;
        return kIOReturnSuccess;
    }
};

OSDefineMetaClassAndStructors(Nt01Audio, IOService)

extern "C" int nt01_audio_service_register(void) {
    static volatile int32_t stage = 0;
    const int32_t cur = __atomic_load_n(&stage, __ATOMIC_ACQUIRE);
    if (cur == 1) return 0;
    if (cur < 0) return cur;

    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) { __atomic_store_n(&stage, -1, __ATOMIC_RELEASE); return -1; }
    nt01_audio_service_static_init();
    if (OSMetaClass::postModLoad(handle) != kOSReturnSuccess) {
        __atomic_store_n(&stage, -2, __ATOMIC_RELEASE);
        return -2;
    }

    IOService *parent = IOService::getPlatform();
    Nt01Audio *svc = OSTypeAlloc(Nt01Audio);
    if (!svc || !parent || !svc->init(nullptr) || !svc->attach(parent)) {
        OSSafeReleaseNULL(svc);
        __atomic_store_n(&stage, -3, __ATOMIC_RELEASE);
        return -3;
    }
    if (!svc->start(parent) || !svc->startAudioService()) {
        svc->detach(parent);
        svc->release();
        __atomic_store_n(&stage, -4, __ATOMIC_RELEASE);
        return -4;
    }
    svc->retain();  // hold one reference for driver lifetime in addition to registry ownership
    __atomic_store_n(&stage, 1, __ATOMIC_RELEASE);
    IOLog("NT01 Audio: IOKit service %s registered (UserClient %s)\n",
          NT01_AUDIO_SERVICE_NAME, NT01_AUDIO_UC_CLASS);
    return 0;
}
