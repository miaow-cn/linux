// SPDX-License-Identifier: GPL-2.0-only
#include <linux/bitfield.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/preempt.h>
#include <linux/sched.h>
#include <linux/string.h>

#include <asm/cputype.h>
#include <asm/elf.h>
#include <asm/thread_notify.h>
#include <asm/user.h>
#include <asm/v7m.h>
#include <asm/vfp.h>

static bool have_vfp __ro_after_init;

static void v7m_vfp_save(struct vfp_hard_struct *state)
{
	asm volatile(".fpu fpv5-d16\n\t"
		     "vstmia %1, {d0-d15}\n\t"
		     "vmrs %0, fpscr"
		     : "=r" (state->fpscr) : "r" (state->fpregs) : "memory");
}

static void v7m_vfp_load(const struct vfp_hard_struct *state)
{
	asm volatile(".fpu fpv5-d16\n\t"
		     "vldmia %0, {d0-d15}\n\t"
		     "vmsr fpscr, %1"
		     : : "r" (state->fpregs), "r" (state->fpscr) : "memory");
}

void vfp_sync_hwstate(struct thread_info *thread)
{
	if (!have_vfp || thread != current_thread_info())
		return;

	preempt_disable();
	v7m_vfp_save(&thread->vfpstate.hard);
	preempt_enable();
}

void vfp_flush_hwstate(struct thread_info *thread)
{
	if (!have_vfp || thread != current_thread_info())
		return;

	preempt_disable();
	v7m_vfp_load(&thread->vfpstate.hard);
	preempt_enable();
}

int vfp_preserve_user_clear_hwstate(struct user_vfp *ufp,
				   struct user_vfp_exc *ufp_exc)
{
	struct thread_info *thread = current_thread_info();
	struct vfp_hard_struct *state = &thread->vfpstate.hard;

	vfp_sync_hwstate(thread);
	memcpy(ufp->fpregs, state->fpregs, sizeof(state->fpregs));
	ufp->fpscr = state->fpscr;
	/* FPv5-D16 has no FPEXC or FPSCR vector length/stride fields. */
	*ufp_exc = (struct user_vfp_exc) {};
	return 0;
}

int vfp_restore_user_hwstate(struct user_vfp *ufp, struct user_vfp_exc *ufp_exc)
{
	struct vfp_hard_struct *state = &current_thread_info()->vfpstate.hard;

	if (have_vfp) {
		preempt_disable();
		memcpy(state->fpregs, ufp->fpregs, sizeof(state->fpregs));
		state->fpscr = ufp->fpscr;
		v7m_vfp_load(state);
		preempt_enable();
	}
	return 0;
}

static int v7m_vfp_notifier(struct notifier_block *self, unsigned long cmd, void *v)
{
	struct thread_info *thread = v;
	struct thread_info *current_ti = current_thread_info();

	switch (cmd) {
	case THREAD_NOTIFY_SWITCH:
		v7m_vfp_save(&current_ti->vfpstate.hard);
		v7m_vfp_load(&thread->vfpstate.hard);
		break;
	case THREAD_NOTIFY_FLUSH:
		preempt_disable();
		memset(&thread->vfpstate, 0, sizeof(thread->vfpstate));
		v7m_vfp_load(&thread->vfpstate.hard);
		preempt_enable();
		break;
	case THREAD_NOTIFY_COPY:
		vfp_sync_hwstate(current_ti);
		thread->vfpstate = current_ti->vfpstate;
		break;
	}

	return NOTIFY_DONE;
}

static struct notifier_block v7m_vfp_nb = {
	.notifier_call = v7m_vfp_notifier,
};

static int __init v7m_vfp_init(void)
{
	void __iomem *scb = BASEADDR_V7M_SCB;
	void __iomem *fpu = BASEADDR_V7M_FPU;
	u32 cpacr, mvfr0, fpccr;
	int ret;

	if (read_cpuid_part() != ARM_CPU_PART_CORTEX_M7)
		return 0;

	cpacr = readl_relaxed(scb + V7M_SCB_CPACR) & ~V7M_SCB_CPACR_CP10_CP11;
	mvfr0 = readl_relaxed(fpu + V7M_FPU_MVFR0);
	if (FIELD_GET(MVFR0_DP_MASK, mvfr0) != 2 ||
	    FIELD_GET(MVFR0_A_SIMD_MASK, mvfr0) != 1) {
		writel_relaxed(cpacr, scb + V7M_SCB_CPACR);
		dsb(sy);
		isb();
		pr_info("VFP: double-precision FPv5-D16 not present\n");
		return 0;
	}

	/* Keep basic exception frames; the soft-float kernel switches all FP state. */
	fpccr = readl_relaxed(fpu + V7M_FPU_FPCCR);
	fpccr &= ~(V7M_FPU_FPCCR_ASPEN | V7M_FPU_FPCCR_LSPEN);
	writel_relaxed(fpccr, fpu + V7M_FPU_FPCCR);
	writel_relaxed(cpacr | V7M_SCB_CPACR_CP10_CP11, scb + V7M_SCB_CPACR);
	dsb(sy);
	isb();
	v7m_vfp_load(&current_thread_info()->vfpstate.hard);

	ret = thread_register_notifier(&v7m_vfp_nb);
	if (ret) {
		writel_relaxed(cpacr, scb + V7M_SCB_CPACR);
		dsb(sy);
		isb();
		pr_err("VFP: failed to register Cortex-M context switch notifier: %d\n", ret);
		return ret;
	}

	have_vfp = true;
	elf_hwcap |= HWCAP_VFP | HWCAP_VFPv3 | HWCAP_VFPv3D16 | HWCAP_VFPv4;
	pr_info("VFP: Cortex-M7 FPv5-D16 enabled\n");
	return 0;
}
core_initcall(v7m_vfp_init);
