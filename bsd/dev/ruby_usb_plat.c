/*
 * 0329a5: L0 platform moved verbatim from ruby_usb.c.
 *
 * IPPC status wait and the vendor U2/U3 PHY power sequences.  Register
 * accessors are local copies of the ruby_usb.c ones so the moved bodies
 * keep the same ordering (store then dsb, load then dmb oshld).
 */
#if defined(ARM64_BOARD_CONFIG_SWEET)

#include <sys/param.h>
#include <sys/systm.h>
#include <kern/clock.h>
#include <mach/vm_types.h>
#include <machine/machine_routines.h>

#include "ruby_usb_plat.h"

static inline uint32_t
ruby_rd32(vm_offset_t base, uint32_t off)
{
    uint32_t v = *(volatile uint32_t *)(base + off);
    __asm__ volatile("dmb oshld" ::: "memory");
    return v;
}

static inline void
ruby_wr32(vm_offset_t base, uint32_t off, uint32_t v)
{
    *(volatile uint32_t *)(base + off) = v;
    __asm__ volatile("dsb sy" ::: "memory");
}

int
ruby_usb_wait_sts(vm_offset_t ippc, uint32_t *s1_out, uint32_t *s2_out)
{
    uint32_t want = STS_SYSPLL | STS_REF_RST | STS_SYS125 | STS_U3_RST;
    uint32_t s1 = 0, s2 = 0;

    for (int i = 0; i < 2000; i++) {
        s1 = ruby_rd32(ippc, 0x10);
        s2 = ruby_rd32(ippc, 0x14);
        if ((s1 & want) == want && (s2 & STS2_U2_RST))
            break;
        delay(100);
    }
    *s1_out = s1;
    *s2_out = s2;
    return ((s1 & want) == want && (s2 & STS2_U2_RST)) ? 0 : -1;
}

void
ruby_usb_u3_phy_on(vm_offset_t phy)
{
    uint32_t v;

    v = ruby_rd32(phy, PHY_U3_PHYA + 0x04);       /* RG_SSUSB_VA_ON */
    v |= (1u << 29);
    ruby_wr32(phy, PHY_U3_PHYA + 0x04, v);

    v = ruby_rd32(phy, PHY_U3_SPLLC + 0x18);      /* XTAL RX */
    v |= (1u << 9) | (1u << 8);
    ruby_wr32(phy, PHY_U3_SPLLC + 0x18, v);

    v = ruby_rd32(phy, PHY_U3_PHYA_DA0);          /* XTAL_EXT_EN_U3 */
    v &= ~(0x3u << 10);
    v |= (2u << 10);
    ruby_wr32(phy, PHY_U3_PHYA_DA0, v);

    v = ruby_rd32(phy, PHY_U3_CHIP + 0x0c);       /* release IP reset */
    v &= ~((1u << 31) | (1u << 29));
    ruby_wr32(phy, PHY_U3_CHIP + 0x0c, v);

    v = ruby_rd32(phy, PHY_U3_CHIP + 0x10);       /* release PHYD reset */
    v &= ~((1u << 25) | (1u << 24));
    ruby_wr32(phy, PHY_U3_CHIP + 0x10, v);
}

/*
 * 0203: vendor u2_phy_instance_power_off cold-soak, phy-mtk-tphy.c
 * :1362-1451.  MT6877 takes the CONFIG_MACH_MT6781=unset branch, so the
 * full SUSPENDM/REV6/800us analog reset is compiled; avoid_rx_sen_
 * degradation is false for generic-tphy-v2, so the :1433 block is skipped.
 * This is the vendor cold-enable cycle never exercised here before (0189C
 * only did microsecond pokes).  It runs before the board eye props so the
 * golden REV6=2/ACR5 written afterwards wins over the transient REV6=1.
 * REV6 is masked-then-set (not the vendor's bare |=) because the pre-soak
 * REV6 is not guaranteed 0 on this board.
 */
void
ruby_usb_u2_phy_off(vm_offset_t phy)
{
    uint32_t v;

    v = ruby_rd32(phy, PHY_U2_DTM0);              /* clear FORCE_UART_EN */
    v &= ~DTM0_FORCE_UART_EN;
    ruby_wr32(phy, PHY_U2_DTM0, v);

    v = ruby_rd32(phy, PHY_U2_DTM1);              /* clear RG_UART_EN */
    v &= ~DTM1_RG_UART_EN;
    ruby_wr32(phy, PHY_U2_DTM1, v);

    v = ruby_rd32(phy, PHY_U2_ACR4);              /* clear GPIO mask */
    v &= ~(ACR4_GPIO_CTL | ACR4_GPIO_MODE);
    ruby_wr32(phy, PHY_U2_ACR4, v);

    v = ruby_rd32(phy, PHY_U2_ACR6);              /* clear BC11 */
    v &= ~ACR6_BC11_SW_EN;
    ruby_wr32(phy, PHY_U2_ACR6, v);

    v = ruby_rd32(phy, PHY_U2_ACR6);              /* OTG disable */
    v &= ~ACR6_OTG_VBUSCMP_EN;
    ruby_wr32(phy, PHY_U2_ACR6, v);

    v = ruby_rd32(phy, PHY_U2_DTM1);              /* VBUS/AVALID off */
    v &= ~(DTM1_RG_VBUSVALID | DTM1_RG_AVALID);
    v |= DTM1_RG_SESSEND;
    ruby_wr32(phy, PHY_U2_DTM1, v);

    v = ruby_rd32(phy, PHY_U2_DTM0);              /* force suspend */
    v |= DTM0_RG_SUSPENDM | DTM0_FORCE_SUSPENDM;
    ruby_wr32(phy, PHY_U2_DTM0, v);

    delay(2000);                                  /* vendor mdelay(2) */

    v = ruby_rd32(phy, PHY_U2_DTM0);              /* XCVRSEL=1 + part */
    v &= ~DTM0_FORCE_DATAIN;
    v |= (1u << 4) | DTM0_PART_MASK;
    ruby_wr32(phy, PHY_U2_DTM0, v);

    v = ruby_rd32(phy, PHY_U2_ACR6);              /* REV6=1 (transient) */
    v = (v & ~ACR6_REV6_SEL) | (1u << 30);
    ruby_wr32(phy, PHY_U2_ACR6, v);

    delay(800);                                   /* vendor udelay(800) */

    v = ruby_rd32(phy, PHY_U2_DTM0);              /* release suspend */
    v &= ~DTM0_RG_SUSPENDM;
    ruby_wr32(phy, PHY_U2_DTM0, v);

    delay(1);                                     /* vendor udelay(1) */
}

void
ruby_usb_u2_phy_on(vm_offset_t phy)
{
    uint32_t v;

    /* u2_phy_instance_init (tphy v2, generic-tphy-v2). */
    v = ruby_rd32(phy, PHY_U2_DTM0);
    v &= ~(DTM0_FORCE_UART_EN | DTM0_FORCE_SUSPENDM);
    v |= (1u << 4);                              /* XCVRSEL = 1 */
    ruby_wr32(phy, PHY_U2_DTM0, v);

    v = ruby_rd32(phy, PHY_U2_DTM1);
    v &= ~DTM1_RG_UART_EN;
    ruby_wr32(phy, PHY_U2_DTM1, v);

    v = ruby_rd32(phy, PHY_U2_ACR0);
    v |= ACR0_INTR_EN;
    ruby_wr32(phy, PHY_U2_ACR0, v);

    v = ruby_rd32(phy, PHY_U2_ACR5);
    v &= ~ACR5_HS_100U_U3_EN;
    ruby_wr32(phy, PHY_U2_ACR5, v);

    v = ruby_rd32(phy, PHY_U2_ACR4);
    v &= ~(ACR4_GPIO_CTL | ACR4_GPIO_MODE);
    ruby_wr32(phy, PHY_U2_ACR4, v);

    v = ruby_rd32(phy, PHY_U2_ACR6);
    v &= ~(ACR6_BC11_SW_EN | 0xfu);
    v |= 2u;                                     /* SQTH = 2 */
    ruby_wr32(phy, PHY_U2_ACR6, v);

    /*
     * 0203: vendor cold-enable cycle.  Run the power_off cold-soak here,
     * after instance_init and before the board eye props below, so the
     * golden eye (REV6=2/ACR5) is the last write and overrides the soak's
     * transient REV6=1.  Boot-enable only (reattach unchanged, single
     * variable).
     */
    ruby_usb_u2_phy_off(phy);

    /*
     * 0185/0187: board eye tuning from ruby-mt6877.dtsi &u2port0
     * (model "RUBY"): VRT=6, TERM=3, REV6=2, DISCTH=13, SQTH=2.
     * Vendor order is instance_init -> efuse -> props_set -> power_on,
     * so this sits before the SUSPENDM sequence below.
     */
    v = ruby_rd32(phy, PHY_U2_ACR1);
    v &= ~(ACR1_VRT_SEL | ACR1_TERM_SEL);
    v |= (RUBY_U2_EYE_VRT << 12) | (RUBY_U2_EYE_TERM << 8);
    ruby_wr32(phy, PHY_U2_ACR1, v);

    v = ruby_rd32(phy, PHY_U2_ACR6);
    v &= ~(ACR6_REV6_SEL | ACR6_DISCTH_SEL | ACR6_SQTH_SEL);
    v |= (RUBY_U2_EYE_REV6 << 30) | (RUBY_U2_EYE_DISC << 4) |
        RUBY_U2_SQTH;
    ruby_wr32(phy, PHY_U2_ACR6, v);
    printf("RUBY USB: PHY eye acr1=0x%08x acr6=0x%08x\n",
        ruby_rd32(phy, PHY_U2_ACR1), ruby_rd32(phy, PHY_U2_ACR6));

    /* u2_phy_instance_power_on. */
    v = ruby_rd32(phy, PHY_U2_DTM0);
    v |= DTM0_FORCE_SUSPENDM;
    ruby_wr32(phy, PHY_U2_DTM0, v);
    v = ruby_rd32(phy, PHY_U2_DTM0);
    v &= ~DTM0_RG_SUSPENDM;
    ruby_wr32(phy, PHY_U2_DTM0, v);
    v = ruby_rd32(phy, PHY_U2_DTM0);
    v |= DTM0_RG_SUSPENDM;
    ruby_wr32(phy, PHY_U2_DTM0, v);
    delay(30);
    v = ruby_rd32(phy, PHY_U2_DTM0);
    v &= ~DTM0_FORCE_SUSPENDM;
    ruby_wr32(phy, PHY_U2_DTM0, v);
    v = ruby_rd32(phy, PHY_U2_DTM0);
    v &= ~DTM0_RG_SUSPENDM;
    ruby_wr32(phy, PHY_U2_DTM0, v);
    v = ruby_rd32(phy, PHY_U2_DTM0);
    v &= ~DTM0_FORCE_UART_EN;
    ruby_wr32(phy, PHY_U2_DTM0, v);
    v = ruby_rd32(phy, PHY_U2_DTM1);
    v &= ~DTM1_RG_UART_EN;
    ruby_wr32(phy, PHY_U2_DTM1, v);
    v = ruby_rd32(phy, PHY_U2_ACR4);
    v &= ~(ACR4_GPIO_CTL | ACR4_GPIO_MODE);
    ruby_wr32(phy, PHY_U2_ACR4, v);
    v = ruby_rd32(phy, PHY_U2_DTM0);
    v &= ~DTM0_FORCE_SUSPENDM;
    ruby_wr32(phy, PHY_U2_DTM0, v);
    v = ruby_rd32(phy, PHY_U2_DTM0);
    v &= ~(DTM0_RG_XCVRSEL | DTM0_RG_DATAIN | DTM0_PART_MASK);
    ruby_wr32(phy, PHY_U2_DTM0, v);
    v = ruby_rd32(phy, PHY_U2_ACR6);
    v &= ~ACR6_BC11_SW_EN;
    ruby_wr32(phy, PHY_U2_ACR6, v);
    v = ruby_rd32(phy, PHY_U2_ACR6);
    v |= ACR6_OTG_VBUSCMP_EN;
    ruby_wr32(phy, PHY_U2_ACR6, v);
    v = ruby_rd32(phy, PHY_U2_DTM1);
    v |= DTM1_RG_VBUSVALID | DTM1_RG_AVALID;
    v &= ~DTM1_RG_SESSEND;
    ruby_wr32(phy, PHY_U2_DTM1, v);

    /*
     * 0194: FM calibration retired.  The 0189C live sweep selected
     * SRCTRL=5 (ACR5=0x40805000) as the golden board value; the FM
     * counter never oscillated on this port, so it is not a selector.
     */
    ruby_wr32(phy, PHY_U2_ACR5, RUBY_GOLDEN_ACR5);
    printf("RUBY USB: golden acr5=0x%08x\n", ruby_rd32(phy, PHY_U2_ACR5));
}

#endif /* ARM64_BOARD_CONFIG_SWEET */
