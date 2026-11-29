/*
 * Ruby board config: generic ARMv8.2-A, 16K pages, GICv3, PSCI.
 *
 * Thin wrapper over the upstream Sweet board constants (APSL; see
 * ACKNOWLEDGEMENTS.md); MT6877-specific addresses come from the device tree.
 */
#ifndef _PEXPERT_ARM64_RUBY_H
#define _PEXPERT_ARM64_RUBY_H

#define RUBY 1
#include <pexpert/arm64/SWEET.h>

#endif /* _PEXPERT_ARM64_RUBY_H */