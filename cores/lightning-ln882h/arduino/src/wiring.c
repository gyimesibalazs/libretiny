/* Copyright (c) Etienne Le Cousin 2024-02-17. */

#include <ArduinoPrivate.h>

#ifndef portNVIC_SYSTICK_CURRENT_VALUE_REG
#define portNVIC_SYSTICK_CURRENT_VALUE_REG (*((volatile uint32_t *)0xe000e018))
#endif
#ifndef portNVIC_SYSTICK_LOAD_REG
#define portNVIC_SYSTICK_LOAD_REG (*((volatile uint32_t *)0xe000e014))
#endif

// Delays count CPU cycles on the DWT cycle counter (the SDK's runtime.c uses it too), which also runs while an
// interrupt holds the CPU. The NOP loop used before for up to 100 us was calibrated for one code placement and ran
// ~17 % short from the cached flash (50 us took 42 us); micros() above that is 1 us coarse. The 32-bit counter
// wraps after ~26.8 s at 160 MHz, so longer delays fall back to micros().
#define DELAY_CYCLES_MAX_US 20000000

void delayMicroseconds(unsigned int us) {
	if (us == 0)
		return;
	if (us > DELAY_CYCLES_MAX_US || (DWT->CTRL & DWT_CTRL_NOCYCCNT_Msk)) {
		uint32_t t0 = micros();
		// unsigned difference: correct across the 32-bit wrap of micros()
		while ((uint32_t)(micros() - t0) < us) {}
		return;
	}
	uint32_t t0 = DWT->CYCCNT;
	if (!(DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk)) {
		CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
		DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
		t0 = DWT->CYCCNT;
	}
	uint32_t cycles = us * (SystemCoreClock / 1000000);
	while ((uint32_t)(DWT->CYCCNT - t0) < cycles) {}
}

unsigned long millis(void) {
	return (__get_IPSR() == 0) ? xTaskGetTickCount() : xTaskGetTickCountFromISR();
}

unsigned long micros(void) {
	// SysTick counts down from LOAD to 0 once per RTOS tick (1 ms)
	uint32_t load = portNVIC_SYSTICK_LOAD_REG + 1;
	uint32_t tick, value;

	if (__get_IPSR() == 0) {
		// retry if the tick interrupt ran between the two reads
		do {
			tick  = xTaskGetTickCount();
			value = portNVIC_SYSTICK_CURRENT_VALUE_REG;
		} while (tick != xTaskGetTickCount());
	} else {
		tick  = xTaskGetTickCountFromISR();
		value = portNVIC_SYSTICK_CURRENT_VALUE_REG;
	}
	// with the tick interrupt held off (ISR, masked interrupts) SysTick may have
	// wrapped already: the tick count is then one behind the counter value
	if ((SCB->ICSR & SCB_ICSR_PENDSTSET_Msk) && value > load / 2)
		tick++;

	return tick * 1000 + (load - 1 - value) * 1000 / load;
}

void pinRemoveMode(PinInfo *pin, uint32_t mask) {
	PinData *data	   = pinData(pin);
	uint32_t base	   = GPIO_GET_BASE(pin->gpio);
	gpio_pin_t gpioPin = GPIO_GET_PIN(pin->gpio);
	if ((mask & PIN_PWM) && (pin->enabled & PIN_PWM)) {
		pwmRelease(pin, data);
		pinDisable(pin, PIN_PWM);
	}
	// IRQ before GPIO: it must not depend on data->gpio, which is freed below
	if ((mask & PIN_IRQ) && (pin->enabled & PIN_IRQ)) {
		data->irqHandler = NULL;
		hal_gpio_pin_it_en(base, gpioPin, HAL_DISABLE);
		pinDisable(pin, PIN_IRQ);
	}
	if ((mask & PIN_GPIO) && (pin->enabled & PIN_GPIO)) {
		hal_gpio_pin_direction_set(base, gpioPin, GPIO_INPUT);
		free(data->gpio);
		data->gpio = NULL;
		pinDisable(pin, PIN_GPIO);
	}
}
