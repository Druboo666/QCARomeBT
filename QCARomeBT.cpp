// Firmware uploader for the Qualcomm Atheros QCA6174A (ROME 3.2, ROM 0x302)
// Bluetooth function, USB 0b05:1825. Sequence follows Linux btusb_setup_qca().
// The device is left closed afterwards; macOS' bluetoothd drives it directly.
// Boot-arg -qcabtoff (or -x) disables the kext; -qcabtkeep leaves bluetoothd
// running after wake; -qcabtnoreset skips the HCI Reset of a controller that
// kept its firmware; -qcabtnokeep stops keeping bluetoothd's file in memory.
#include <IOKit/IOLib.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/usb/IOUSBHostDevice.h>
#include <IOKit/usb/IOUSBHostInterface.h>
#include <IOKit/usb/IOUSBHostPipe.h>
#include <pexpert/pexpert.h>
#include <kern/thread_call.h>
#include <mach/mach_time.h>
#include <sys/proc.h>
#include <sys/vnode.h>
#include <sys/fcntl.h>
#include <libkern/OSByteOrder.h>
#include <libkern/OSKextLib.h>
#include "Firmware.h"

#define QLOG(fmt,...) IOLog("QCARomeBT: " fmt "\n",##__VA_ARGS__)

namespace {
constexpr uint32_t kROM=0x302, kChunk=4096;
constexpr uint16_t kRampatchHeader=28, kNVMHeader=4;
constexpr uint8_t kDownload=0x01, kCheckStatus=0x05, kGetVersion=0x09;
constexpr uint8_t kPatched=0x80, kConfigured=0x40;
constexpr uint8_t kBulkOut=0x02;
constexpr uint32_t kTimeoutMs=5000;
constexpr int kSigKill=9;
// Time asleep since boot when the device was last set up (ns; Intel TSC units).
uint64_t gSleptAtSetup=0;
bool gWasSetUp=false;
}

class QCARomeBT : public IOService {
    OSDeclareDefaultStructors(QCARomeBT)
public:
    bool start(IOService *provider) override;
private:
    IOReturn control(uint8_t type,uint8_t request,const void *out,void *in,uint16_t length);
    IOReturn bulk(IOUSBHostPipe *pipe,const uint8_t *data,uint32_t length);
    IOReturn download(IOUSBHostPipe *pipe,const uint8_t *data,uint32_t length,uint16_t header);
    IOReturn setup();
    IOReturn upload(uint8_t status);
    IOReturn hciReset();
    IOUSBHostInterface *copyInterface0();
    IOUSBHostDevice *_device=nullptr;
};
OSDefineMetaClassAndStructors(QCARomeBT,IOService)

static uint32_t le32(const uint8_t *p){return p[0]|(uint32_t(p[1])<<8)|(uint32_t(p[2])<<16)|(uint32_t(p[3])<<24);}

IOReturn QCARomeBT::control(uint8_t type,uint8_t request,const void *out,void *in,uint16_t length) {
    StandardUSB::DeviceRequest r{};
    r.bmRequestType=type;r.bRequest=request;r.wValue=0;r.wIndex=0;r.wLength=length;
    IOBufferMemoryDescriptor *buffer=_device->createIOBuffer(out?kIODirectionOut:kIODirectionIn,length);
    if(!buffer)return kIOReturnNoMemory;
    if(out)bcopy(out,buffer->getBytesNoCopy(),length);else bzero(buffer->getBytesNoCopy(),length);
    uint32_t done=0;
    IOReturn result=buffer->prepare();
    if(result==kIOReturnSuccess){
        result=_device->deviceRequest(this,r,buffer,done,kTimeoutMs);
        buffer->complete();
    }
    if(result==kIOReturnSuccess && done!=length)result=kIOReturnUnderrun;
    if(result==kIOReturnSuccess && in)bcopy(buffer->getBytesNoCopy(),in,length);
    buffer->release();
    return result;
}

IOReturn QCARomeBT::bulk(IOUSBHostPipe *pipe,const uint8_t *data,uint32_t length) {
    IOBufferMemoryDescriptor *buffer=_device->createIOBuffer(kIODirectionOut,length);
    if(!buffer)return kIOReturnNoMemory;
    bcopy(data,buffer->getBytesNoCopy(),length);
    uint32_t done=0;
    IOReturn result=buffer->prepare();
    if(result==kIOReturnSuccess){
        result=pipe->io(buffer,length,done,kTimeoutMs);
        buffer->complete();
    }
    if(result==kIOReturnSuccess && done!=length)result=kIOReturnUnderrun;
    buffer->release();
    return result;
}

IOReturn QCARomeBT::download(IOUSBHostPipe *pipe,const uint8_t *data,uint32_t length,uint16_t header) {
    IOReturn result=control(0x40,kDownload,data,nullptr,header);
    if(result!=kIOReturnSuccess){QLOG("download header failed: 0x%x",result);return result;}
    IOSleep(20); // The bulk endpoint needs time to switch from ACL to DFU.
    for(uint32_t at=header;at<length;){
        const uint32_t size=length-at<kChunk?length-at:kChunk;
        result=bulk(pipe,data+at,size);
        if(result!=kIOReturnSuccess){QLOG("download failed at %u/%u: 0x%x",at,length,result);return result;}
        at+=size;
    }
    IOSleep(10);
    return kIOReturnSuccess;
}

IOUSBHostInterface *QCARomeBT::copyInterface0() {
    OSIterator *iterator=_device->getChildIterator(gIOServicePlane);
    if(!iterator)return nullptr;
    IOUSBHostInterface *found=nullptr;
    while(OSObject *object=iterator->getNextObject()){
        auto *candidate=OSDynamicCast(IOUSBHostInterface,object);
        if(!candidate)continue;
        const auto *d=candidate->getInterfaceDescriptor();
        if(d && d->bInterfaceNumber==0){found=candidate;found->retain();break;}
    }
    iterator->release();
    return found;
}

IOReturn QCARomeBT::upload(uint8_t status) {
    IOReturn result=_device->setConfiguration(1,false);
    if(result!=kIOReturnSuccess){QLOG("set configuration failed: 0x%x",result);return result;}
    IOUSBHostInterface *interface=copyInterface0();
    if(!interface){QLOG("interface 0 missing");return kIOReturnNotFound;}
    if(!interface->open(this)){QLOG("cannot open interface 0");interface->release();return kIOReturnExclusiveAccess;}
    IOUSBHostPipe *pipe=interface->copyPipe(kBulkOut);
    if(!pipe){QLOG("bulk pipe missing");result=kIOReturnNotFound;}
    if(result==kIOReturnSuccess && !(status&kPatched)){
        result=download(pipe,kRampatch,sizeof(kRampatch),kRampatchHeader);
        if(result==kIOReturnSuccess)QLOG("rampatch loaded");
    }
    if(result==kIOReturnSuccess && !(status&kConfigured)){
        result=download(pipe,kNVM,sizeof(kNVM),kNVMHeader);
        if(result==kIOReturnSuccess)QLOG("NVM loaded");
    }
    if(pipe)pipe->release();
    interface->close(this);
    interface->release();
    IOSleep(100);
    return result;
}

// When the controller re-enumerates with its firmware still loaded (sleep with
// USB standby power), it keeps its HCI state from before and sometimes ignores
// bluetoothd's first command (STATUS 408). Once it never recovered and needed
// a power cut. Reset it here, like a fresh power-on, and consume the event so
// bluetoothd starts with an empty queue.
namespace {
struct EventWait {IOLock *lock;bool done;IOReturn status;uint32_t bytes;};
void eventDone(void *,void *parameter,IOReturn status,uint32_t bytes) {
    auto *wait=static_cast<EventWait *>(parameter);
    IOLockLock(wait->lock);
    wait->status=status;wait->bytes=bytes;wait->done=true;
    IOLockWakeup(wait->lock,wait,false);
    IOLockUnlock(wait->lock);
}
}

IOReturn QCARomeBT::hciReset() {
    IOReturn result=_device->setConfiguration(1,false);
    if(result!=kIOReturnSuccess){QLOG("reset: set configuration failed: 0x%x",result);return result;}
    IOUSBHostInterface *interface=copyInterface0();
    if(!interface){QLOG("reset: interface 0 missing");return kIOReturnNotFound;}
    if(!interface->open(this)){QLOG("reset: cannot open interface 0");interface->release();return kIOReturnExclusiveAccess;}
    uint8_t eventAddress=0;
    // Interrupt IN endpoint of interface 0, alternate 0 (0x81 on this card).
    if(const auto *config=interface->getConfigurationDescriptor()){
        const auto *p=reinterpret_cast<const uint8_t *>(config);
        const uint32_t total=USBToHost16(config->wTotalLength);
        bool inside=false;
        for(uint32_t at=0;at+2<=total && p[at]>=2 && at+p[at]<=total;at+=p[at]){
            if(p[at+1]==4 && p[at]>=9)inside=p[at+2]==0 && p[at+3]==0;
            else if(inside && p[at+1]==5 && p[at]>=7 && (p[at+2]&0x80) && (p[at+3]&3)==3){eventAddress=p[at+2];break;}
        }
    }
    IOUSBHostPipe *pipe=eventAddress?interface->copyPipe(eventAddress):nullptr;
    IOBufferMemoryDescriptor *buffer=pipe?_device->createIOBuffer(kIODirectionIn,64):nullptr;
    IOLock *lock=IOLockAlloc();
    result=kIOReturnNoResources;
    if(pipe && buffer && lock && buffer->prepare()==kIOReturnSuccess){
        static const uint8_t command[3]={0x03,0x0c,0x00}; // HCI_Reset
        uint64_t deadline;
        clock_interval_to_deadline(2000,kMillisecondScale,&deadline);
        result=kIOReturnTimeout;
        // Earlier events may still be queued; read until Reset's Command Complete.
        for(int event=0;event<8;++event){
            EventWait wait{lock,false,kIOReturnSuccess,0};
            IOUSBHostCompletion completion{this,eventDone,&wait};
            if(pipe->io(buffer,64,&completion,0)!=kIOReturnSuccess){result=kIOReturnError;break;}
            if(event==0){
                const IOReturn sent=control(0x20,0x00,command,nullptr,sizeof(command));
                if(sent!=kIOReturnSuccess)QLOG("reset: command failed: 0x%x",sent);
            }
            IOLockLock(lock);
            while(!wait.done && IOLockSleepDeadline(lock,&wait,deadline,THREAD_UNINT)!=THREAD_TIMED_OUT){}
            const bool done=wait.done;
            IOLockUnlock(lock);
            if(!done){
                pipe->abort(IOUSBHostIOSource::kAbortSynchronous,kIOReturnAborted,this);
                IOLockLock(lock);
                while(!wait.done)IOLockSleep(lock,&wait,THREAD_UNINT);
                IOLockUnlock(lock);
                break;
            }
            if(wait.status!=kIOReturnSuccess){result=wait.status;break;}
            const auto *e=static_cast<const uint8_t *>(buffer->getBytesNoCopy());
            if(wait.bytes>=6 && e[0]==0x0e && e[3]==0x03 && e[4]==0x0c){
                result=e[5]==0?kIOReturnSuccess:kIOReturnError;
                setProperty("QCAResetStatus",uint64_t(e[5]),8);
                if(event)QLOG("reset: skipped %d queued event(s)",event);
                break;
            }
        }
        buffer->complete();
    }
    if(lock)IOLockFree(lock);
    if(buffer)buffer->release();
    if(pipe)pipe->release();
    interface->close(this);
    interface->release();
    QLOG("HCI reset result 0x%x (event endpoint 0x%02x)",result,eventAddress);
    return result;
}

IOReturn QCARomeBT::setup() {
    uint8_t version[20]{},status=0;
    IOReturn result=control(0xc0,kGetVersion,nullptr,version,sizeof(version));
    if(result!=kIOReturnSuccess){QLOG("version request failed: 0x%x",result);return result;}
    setProperty("QCARomVersion",le32(version),32);
    setProperty("QCAPatchVersion",le32(version+4),32);
    if(le32(version)!=kROM){QLOG("unexpected ROM 0x%x; leaving the device alone",le32(version));return kIOReturnUnsupported;}
    result=control(0xc0,kCheckStatus,nullptr,&status,1);
    if(result!=kIOReturnSuccess){QLOG("status request failed: 0x%x",result);return result;}
    setProperty("QCAStatusBefore",uint64_t(status),8);
    if((status&(kPatched|kConfigured))==(kPatched|kConfigured)){
        QLOG("firmware already present (patch 0x%x, status 0x%02x)",le32(version+4),status);
        // Best effort: a failed reset leaves things as they were before.
        int value=0;
        if(!PE_parse_boot_argn("-qcabtnoreset",&value,sizeof(value)))
            setProperty("QCAResetResult",uint64_t(uint32_t(hciReset())),32);
        return kIOReturnSuccess;
    }
    result=upload(status);
    if(control(0xc0,kCheckStatus,nullptr,&status,1)==kIOReturnSuccess)setProperty("QCAStatusAfter",uint64_t(status),8);
    if(control(0xc0,kGetVersion,nullptr,version,sizeof(version))==kIOReturnSuccess)setProperty("QCAPatchVersion",le32(version+4),32);
    QLOG("upload result 0x%x, patch 0x%x, status 0x%02x",result,le32(version+4),status);
    return result;
}

// After S3 the controller re-enumerates as a new device. bluetoothd notices both
// the removal and the new arrival but never reopens the transport, so every HCI
// command fails until it restarts (what turning Bluetooth off and on does).
// launchd relaunches it at once; pairings and the power setting are kept.
static int bluetoothdPID() {
    OSDictionary *matching=IOService::serviceMatching("IOBluetoothHCIController");
    if(!matching)return 0;
    OSIterator *controllers=IOService::getMatchingServices(matching);
    matching->release();
    if(!controllers)return 0;
    int found=0;
    while(auto *controller=OSDynamicCast(IOService,controllers->getNextObject())){
        OSIterator *clients=controller->getClientIterator();
        if(!clients)continue;
        while(auto *client=OSDynamicCast(IOService,clients->getNextObject())){
            OSObject *object=client->copyProperty("IOUserClientCreator");
            auto *creator=OSDynamicCast(OSString,object);
            const char *text=creator?creator->getCStringNoCopy():nullptr;
            int pid=0;
            if(text && !strncmp(text,"pid ",4))for(text+=4;*text>='0' && *text<='9' && pid<1000000;++text)pid=pid*10+(*text-'0');
            if(object)object->release();
            if(pid<=1)continue;
            char name[33]{};
            proc_name(pid,name,sizeof(name)-1);
            if(!strcmp(name,"bluetoothd"))found=pid;
        }
        clients->release();
    }
    controllers->release();
    return found;
}

static uint64_t sleptTime() {return mach_continuous_time()-mach_absolute_time();}

// Control Center's Bluetooth queue stalls for several seconds around wake. If
// bluetoothd restarts meanwhile, it misses the power-on change and shows "off".
constexpr uint32_t kRestartDelayMs=15000;
thread_call_t gRestartCall=nullptr;
int gStalePID=0;

static void restartBluetoothd(thread_call_param_t,thread_call_param_t) {
    // Slept again: the next re-enumeration schedules its own restart. A changed
    // pid means bluetoothd has already restarted (user toggle or crash).
    const int pid=bluetoothdPID();
    if(sleptTime()>gSleptAtSetup+1000000000ULL || !pid || pid!=gStalePID)return;
    QLOG("restarting bluetoothd (pid %d) for the re-enumerated controller",pid);
    proc_signal(pid,kSigKill);
}

// BlueToolFixup patches bluetoothd in the file's shared cached pages. The file is
// APFS-compressed, and a page-in checks a whole 16 KB block, cached pages included.
// If a page next to a patched one was evicted, that check fails (error 94) and
// bluetoothd dies with SIGBUS at every launch. See acidanthera/bugtracker#2575.
// read() still loads such a page, so read the file regularly: missing pages are
// back before bluetoothd needs them, or at the latest before launchd's next try.
namespace {
constexpr char kDaemonPath[]="/usr/sbin/bluetoothd";
constexpr uint32_t kKeepBuffer=64*1024, kKeepFirstMs=20000, kKeepEveryMs=2000;
constexpr uint32_t kFatMagic=0xcafebabe, kCPUx86_64=0x01000007;
bool gKeepStarted=false;

errno_t readDaemon(vnode_t file,uint8_t *buffer,vfs_context_t context,uint64_t &bytes) {
    kauth_cred_t credential=vfs_context_ucred(context);
    off_t at=0,end=0;
    int left=0;
    errno_t error=vn_rdwr(UIO_READ,file,reinterpret_cast<caddr_t>(buffer),int(kKeepBuffer),0,UIO_SYSSPACE,0,credential,&left,vfs_context_proc(context));
    if(error)return error;
    const uint32_t have=kKeepBuffer-uint32_t(left);
    if(have<kKeepBuffer)return EFTYPE;
    // Only the x86_64 slice of a universal file; the other one is never mapped.
    if(OSReadBigInt32(buffer,0)==kFatMagic){
        const uint32_t count=OSReadBigInt32(buffer,4);
        for(uint32_t i=0;i<count && i<8;++i){
            const uint8_t *arch=buffer+8+i*20;
            if(OSReadBigInt32(arch,0)!=kCPUx86_64)continue;
            at=OSReadBigInt32(arch,8)&~uint32_t(kKeepBuffer-1);
            end=off_t(OSReadBigInt32(arch,8))+OSReadBigInt32(arch,12);
        }
        if(!end)return ENOEXEC;
    }else{
        end=off_t(256)<<20; // Thin file: until the end.
    }
    for(bytes=0;at<end;at+=kKeepBuffer){
        error=vn_rdwr(UIO_READ,file,reinterpret_cast<caddr_t>(buffer),int(kKeepBuffer),at,UIO_SYSSPACE,0,credential,&left,vfs_context_proc(context));
        if(error)return error;
        bytes+=kKeepBuffer-uint32_t(left);
        if(left)break;
    }
    return 0;
}

void keepDaemonResident(void *,wait_result_t) {
    auto *buffer=static_cast<uint8_t *>(IOMalloc(kKeepBuffer));
    vfs_context_t context=vfs_context_create(nullptr);
    if(!buffer || !context){
        QLOG("keep: out of memory");
        if(context)vfs_context_rele(context);
        if(buffer)IOFree(buffer,kKeepBuffer);
        thread_terminate(current_thread());
        return;
    }
    errno_t last=-1;
    for(IOSleep(kKeepFirstMs);;IOSleep(kKeepEveryMs)){
        // This kext starts before the root volume is mounted.
        vnode_t root=vfs_rootvnode();
        if(!root)continue;
        vnode_put(root);
        vnode_t file=nullptr;
        uint64_t bytes=0;
        errno_t error=vnode_open(kDaemonPath,FREAD,0,0,&file,context);
        if(!error){
            error=readDaemon(file,buffer,context,bytes);
            vnode_close(file,FREAD,context); // Reopened each time, never held.
        }
        if(error!=last){ // Once per change, not every round.
            if(error)QLOG("keep: reading %s failed: %d",kDaemonPath,error);
            else QLOG("keep: holding %llu bytes of %s in memory",bytes,kDaemonPath);
            last=error;
        }
    }
}

void startKeeping() {
    int value=0;
    if(gKeepStarted || PE_parse_boot_argn("-qcabtnokeep",&value,sizeof(value)))return;
    // The thread never ends, so the kext must never be unloaded under it.
    if(OSKextRetainKextWithLoadTag(OSKextGetCurrentLoadTag())!=kOSReturnSuccess){QLOG("keep: cannot retain the kext");return;}
    thread_t thread=THREAD_NULL;
    if(kernel_thread_start(keepDaemonResident,nullptr,&thread)!=KERN_SUCCESS){
        OSKextReleaseKextWithLoadTag(OSKextGetCurrentLoadTag());
        QLOG("keep: cannot start the thread");
        return;
    }
    thread_deallocate(thread);
    gKeepStarted=true;
}
}

bool QCARomeBT::start(IOService *provider) {
    int value=0;
    if(PE_parse_boot_argn("-qcabtoff",&value,sizeof(value)) || PE_parse_boot_argn("-x",&value,sizeof(value)))return false;
    _device=OSDynamicCast(IOUSBHostDevice,provider);
    if(!_device || !IOService::start(provider))return false;
    startKeeping();
    IOReturn result=kIOReturnExclusiveAccess;
    if(_device->open(this)){
        for(int attempt=0;attempt<2;++attempt){
            result=setup();
            if(result==kIOReturnSuccess || result==kIOReturnUnsupported)break;
            IOSleep(100);
        }
        _device->close(this);
    }else{
        QLOG("cannot open the device");
    }
    setProperty("QCASetupResult",uint64_t(uint32_t(result)),32);
    registerService();
    if(result==kIOReturnSuccess){
        // Only a re-enumeration across sleep: at boot, or when bluetoothd resets
        // the device itself, its transport is in order. -qcabtkeep disables this.
        const uint64_t slept=sleptTime();
        const bool woke=gWasSetUp && slept>gSleptAtSetup+1000000000ULL;
        gSleptAtSetup=slept;gWasSetUp=true;
        if(woke && !PE_parse_boot_argn("-qcabtkeep",&value,sizeof(value)) && (gStalePID=bluetoothdPID())){
            if(!gRestartCall)gRestartCall=thread_call_allocate(restartBluetoothd,nullptr);
            if(gRestartCall){
                AbsoluteTime deadline;
                clock_interval_to_deadline(kRestartDelayMs,kMillisecondScale,&deadline);
                thread_call_enter_delayed(gRestartCall,deadline);
            }
        }
    }
    return true;
}
