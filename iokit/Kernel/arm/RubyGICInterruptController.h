#ifndef _IOKIT_RUBY_GIC_INTERRUPT_CONTROLLER_H
#define _IOKIT_RUBY_GIC_INTERRUPT_CONTROLLER_H

#include <IOKit/IOInterruptController.h>
#include <IOKit/IOService.h>
#include <mach/vm_types.h>
#include <stdint.h>

class OSDictionary;

class RubyGICInterruptController : public IOInterruptController
{
	OSDeclareDefaultStructors(RubyGICInterruptController);

public:
	bool init(OSDictionary *dictionary = NULL) APPLE_KEXT_OVERRIDE;
	bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
	void free() APPLE_KEXT_OVERRIDE;

	IOReturn registerInterrupt(IOService *nub, int source, void *target,
	    IOInterruptHandler handler, void *refCon) APPLE_KEXT_OVERRIDE;
	IOReturn unregisterInterrupt(IOService *nub,
	    int source) APPLE_KEXT_OVERRIDE;
	IOReturn getInterruptType(IOService *nub, int source,
	    int *interruptType) APPLE_KEXT_OVERRIDE;
	IOReturn enableInterrupt(IOService *nub,
	    int source) APPLE_KEXT_OVERRIDE;
	IOReturn disableInterrupt(IOService *nub,
	    int source) APPLE_KEXT_OVERRIDE;
	IOReturn handleInterrupt(void *refCon, IOService *nub,
	    int source) APPLE_KEXT_OVERRIDE;

	bool vectorCanBeShared(IOInterruptVectorNumber vectorNumber,
	    IOInterruptVector *vector) APPLE_KEXT_OVERRIDE;
	void initVector(IOInterruptVectorNumber vectorNumber,
	    IOInterruptVector *vector) APPLE_KEXT_OVERRIDE;
	int getVectorType(IOInterruptVectorNumber vectorNumber,
	    IOInterruptVector *vector) APPLE_KEXT_OVERRIDE;
	void disableVectorHard(IOInterruptVectorNumber vectorNumber,
	    IOInterruptVector *vector) APPLE_KEXT_OVERRIDE;
	void enableVector(IOInterruptVectorNumber vectorNumber,
	    IOInterruptVector *vector) APPLE_KEXT_OVERRIDE;
	void causeVector(IOInterruptVectorNumber vectorNumber,
	    IOInterruptVector *vector) APPLE_KEXT_OVERRIDE;

private:
	vm_offset_t fGICD;
	uint64_t fTargetMpidr;
	uint32_t fNumVectors;
	uint32_t fSpurious;
	uint32_t fUnhandled;
	uint8_t fTrigger[1024];
	uint8_t fRegistered[1024];

	bool gicPreflight(void);
	bool gicValidate(uint32_t intid);
	void gicProgram(uint32_t intid, uint32_t flags);
	void gicMask(uint32_t intid);
	void gicUnmask(uint32_t intid);
	bool gicRwpWait(void);
	void releaseVectors(void);
	bool specForSource(IOService *nub, int source, uint32_t *intid,
	    uint32_t *flags);
	IOInterruptVector *vectorForSource(IOService *nub, int source);
};

#endif /* _IOKIT_RUBY_GIC_INTERRUPT_CONTROLLER_H */
