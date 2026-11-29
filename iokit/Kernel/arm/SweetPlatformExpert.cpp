/*
 * Minimal device-tree platform expert for Redmi Note 10 Pro (sweet).
 * Uses XNU's normal platform, power-domain and nub initialization. Hardware
 * interrupt and power-management services are supplied by separate drivers.
 */
#include <pexpert/arm64/board_config.h>

#if defined(SWEET)
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <pexpert/pexpert.h>

#include "RubyGICInterruptController.h"
#include "RubyUSBIntService.h"

class SweetPlatformExpert : public IODTPlatformExpert {
	OSDeclareDefaultStructors(SweetPlatformExpert);

public:
	bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
	void processTopLevel(IORegistryEntry *root) APPLE_KEXT_OVERRIDE;
	const char *deleteList(void) APPLE_KEXT_OVERRIDE;
	const char *excludeList(void) APPLE_KEXT_OVERRIDE;
};

OSDefineMetaClassAndStructors(SweetPlatformExpert, IODTPlatformExpert);

static RubyGICInterruptController *gRubyGIC;
static RubyUSBIntService *gRubyUSBIntService;

bool
SweetPlatformExpert::start(IOService *provider)
{
#if defined(A5XELTE)
	IOLog("A5XELTE: starting device-tree platform expert\n");
#else
	IOLog("SWEET: starting device-tree platform expert\n");
#endif
	if (!IODTPlatformExpert::start(provider)) {
		return false;
	}
	registerService();
#if defined(A5XELTE)
	IOLog("A5XELTE: platform expert registered\n");
#else
	IOLog("SWEET: platform expert registered\n");
#endif

	/* RubyGIC: the native interrupt controller for the ruby USB IRQ. */
	{
		int gate = 1;

		if (!PE_parse_boot_argn("rubygic", &gate, sizeof(gate))) {
			gate = 1;
		}
		if (gate) {
			RubyGICInterruptController *gic =
			    new RubyGICInterruptController;
			if (gic && gic->init() && gic->attach(this) &&
			    gic->start(this)) {
				gic->registerService();
				gRubyGIC = gic;
			} else {
				IOLog("RUBY: RubyGIC start failed\n");
				OSSafeRelease(gic);
			}
		}
	}

	/* RubyUSBIntService: MTU3 level-1 groups, opt-in via rubyusbirq=1. */
	if (gRubyGIC) {
		int usbirq = 0;

		if (PE_parse_boot_argn("rubyusbirq", &usbirq,
		    sizeof(usbirq)) && usbirq == 1) {
			RubyUSBIntService *usb = new RubyUSBIntService;
			if (usb && usb->init() && usb->attach(this) &&
			    usb->start(this)) {
				gRubyUSBIntService = usb;
			} else {
				IOLog("RUBY: RubyUSBIntService start failed\n");
				OSSafeRelease(usb);
			}
		}
	}
	return true;
}

const char *
SweetPlatformExpert::deleteList(void)
{
	return "()";
}

const char *
SweetPlatformExpert::excludeList(void)
{
	return "('chosen', 'defaults', 'cpus', 'options')";
}

void
SweetPlatformExpert::processTopLevel(IORegistryEntry *root)
{
	/*
	 * The stock implementation requires an Apple NVRAM /options node.
	 * SWEET has no NVRAM controller; publish real CPU/device nodes without
	 * inventing one. createNubs adds the topology's logical CPU/cluster IDs.
	 */
	IORegistryEntry *cpus = root->childFromPath("cpus", gIODTPlane);
	if (cpus != NULL) {
		createNubs(this, IODTFindMatchingEntries(cpus, kIODTExclusive, NULL));
		cpus->release();
	}
	createNubs(this, IODTFindMatchingEntries(root, kIODTExclusive, excludeList()));

	/*
	 * No AppleARMIO driver publishes the /arm-io children: do it here so
	 * built-in drivers (the display, AppleCLCD) can match them. The GIC is
	 * driven by the platform code and gets no nub. The nubs hang off this
	 * platform expert: IOPlatformDevice::compareName asks its provider.
	 */
	IORegistryEntry *armio = root->childFromPath("arm-io", gIODTPlane);
	if (armio != NULL) {
		createNubs(this, IODTFindMatchingEntries(armio, kIODTExclusive, "('gic')"));
		armio->release();
	}
}

/*
 * hw.target / hw.product come from IODTPlatformExpert: the first root
 * "compatible" string and "model" (D22AP / iPhone10,3 in the ADT), which
 * is what the iPhone userland (MobileGestalt) expects.
 */
#endif /* SWEET */
