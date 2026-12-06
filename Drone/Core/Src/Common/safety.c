#include "safety.h"
#include "actuator.h"
#include "stm32f4xx.h"

#define SAFETY_IWDG_PRESCALER	3U
#define SAFETY_IWDG_RELOAD		1000U
#define SAFETY_IWDG_KEY_START	0xCCCCU
#define SAFETY_IWDG_KEY_UNLOCK	0x5555U
#define SAFETY_IWDG_KEY_FEED	0xAAAAU

void Safety_Fault(void){
	MotorOutput_Stop();
	if(CoreDebug->DHCSR & CoreDebug_DHCSR_C_DEBUGEN_Msk){
		__BKPT(0);	/* a debugger is attached: stop here to look at the fault */
	}
}

void Safety_WatchdogStart(void){
	DBGMCU->APB1FZ |= DBGMCU_APB1_FZ_DBG_IWDG_STOP;	/* pauses while a debugger holds the core */
	IWDG->KR	= SAFETY_IWDG_KEY_START;			/* also turns the LSI clock on */
	IWDG->KR	= SAFETY_IWDG_KEY_UNLOCK;
	IWDG->PR	= SAFETY_IWDG_PRESCALER;
	IWDG->RLR	= SAFETY_IWDG_RELOAD;
	for(uint32_t n = 0; IWDG->SR != 0U && n < 1000000U; n++){}	/* new values taken (~0.2 ms) */
	IWDG->KR	= SAFETY_IWDG_KEY_FEED;
}

void Safety_WatchdogFeed(void){
	IWDG->KR = SAFETY_IWDG_KEY_FEED;
}
