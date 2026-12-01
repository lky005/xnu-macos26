/*
 * Built-in registration for the HakiOS APFS driver on SWEET.
 *
 * APFS is linked into the kernel rather than loaded as a kext, so bsd_init
 * registers it with vfs_fsadd() before the root filesystem is mounted.
 * vfs_fsadd() appends it behind mockfs; vfs_mountroot() tries entries in
 * list order and mockfs always succeeds, so move APFS in front of mockfs
 * while keeping mockfs as the last resort.
 */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/mount.h>
#include <sys/mount_internal.h>
#include <kern/recount.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <machine/machine_routines.h>

extern struct vfsops apfs_vfsops;
extern struct vnodeopv_desc apfs_vnodeop_opv_desc;

/* APFS lock statistics: how long the current thread has been runnable and running. */
void
thread_runnable_and_run_self(uint64_t *runnable, uint64_t *run)
{
	thread_t thread = current_thread();
	boolean_t istate = ml_set_interrupts_enabled(FALSE);
	uint64_t now = mach_absolute_time();

	*runnable = thread->runnable_timer.all_bits + (now - thread->runnable_timer.tstamp);
	*run = recount_current_thread_time_mach();
	ml_set_interrupts_enabled(istate);
}

static vfstable_t sweet_apfs_vfs_handle;

void
sweet_apfs_register(void)
{
	struct vnodeopv_desc *op_descs[] = {
		&apfs_vnodeop_opv_desc,
	};

	struct vfs_fsentry vfe = {
		.vfe_vfsops = &apfs_vfsops,
		.vfe_vopcnt = sizeof(op_descs) / sizeof(op_descs[0]),
		.vfe_opvdescs = op_descs,
		.vfe_fsname = "apfs",
		.vfe_flags = (VFS_TBLNOTYPENUM | VFS_TBLLOCALVOL | VFS_TBLGENERICMNTARGS
		    | VFS_TBL64BITREADY | VFS_TBLVNOP_PAGEOUTV2 | VFS_TBLVNOP_PAGEINV2
		    | VFS_TBLTHREADSAFE | VFS_TBLCANMOUNTROOT | VFS_TBLVNOP_SECLUDE_RENAME
		    | VFS_TBLNATIVEXATTR)
	};

	int ret = vfs_fsadd(&vfe, &sweet_apfs_vfs_handle);
	if (ret) {
		panic("SWEET APFS: vfs_fsadd failed: %d", ret);
	}
	printf("SWEET APFS: registered\n");
}

void
sweet_apfs_prioritize_root(void)
{
	struct vfstable *apfs_entry = NULL;
	struct vfstable *mockfs_entry = NULL;
	struct vfstable *prev, *cur;

	for (cur = vfsconf; cur != NULL; cur = cur->vfc_next) {
		if (!strcmp(cur->vfc_name, "apfs")) {
			apfs_entry = cur;
		} else if (!strcmp(cur->vfc_name, "mockfs")) {
			mockfs_entry = cur;
		}
	}
	if (apfs_entry == NULL || mockfs_entry == NULL ||
	    mockfs_entry == apfs_entry->vfc_next) {
		return;
	}

	prev = NULL;
	for (cur = vfsconf; cur != NULL && cur != apfs_entry;
	    cur = cur->vfc_next) {
		prev = cur;
	}
	if (cur == NULL) {
		return;
	}
	if (prev == NULL) {
		vfsconf = apfs_entry->vfc_next;
	} else {
		prev->vfc_next = apfs_entry->vfc_next;
	}

	prev = NULL;
	for (cur = vfsconf; cur != mockfs_entry; cur = cur->vfc_next) {
		prev = cur;
	}
	if (prev == NULL) {
		apfs_entry->vfc_next = vfsconf;
		vfsconf = apfs_entry;
	} else {
		apfs_entry->vfc_next = mockfs_entry;
		prev->vfc_next = apfs_entry;
	}

	printf("SWEET APFS: vfsconf entry moved ahead of mockfs\n");
}
