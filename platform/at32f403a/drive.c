#include "at32f403a_407_wk_config.h"
#include "boards/foc_test_v1/board.h"
#include "wk_system.h"
#define PERIOD (TIMER_CLOCK_HZ/(2u*CONTROL_HZ))
#if (TIMER_CLOCK_HZ % (CONTROL_HZ * 2u)) || PERIOD>65535 || ADC_TRIGGER_TICKS>=PERIOD
#error Invalid PWM period or sampling instant
#endif
static tmr_type *const timer[AXES]={TMR2,TMR1,TMR8};
static const tmr_channel_select_type ch[3]={TMR_SELECT_CHANNEL_1,TMR_SELECT_CHANNEL_2,TMR_SELECT_CHANNEL_3};
static const adc_channel_select_type inputs[2][AXES]={
    {ADC_CHANNEL_4, ADC_CHANNEL_10, ADC_CHANNEL_15},
    {ADC_CHANNEL_5, ADC_CHANNEL_11, ADC_CHANNEL_8}
};
static int running;
static uint32_t prev_cycle, rem;
extern void sensors_start(void);
extern void sensor_schedule(uint32_t us);
void pin_mode(gpio_type *bank,uint16_t pins,gpio_mode_type mode) {
    gpio_init_type g;
    gpio_default_para_init(&g);
    g.gpio_pins=pins; g.gpio_mode=mode; g.gpio_pull=GPIO_PULL_NONE;
    gpio_init(bank,&g);
}
int at32_fault(unsigned i) {
    return gpio_input_data_bit_read(GPIOC,(uint16_t)(GPIO_PINS_12>>i))==RESET;
}
void at32_pwm(unsigned i,const float duty[3]) {
    unsigned j;
    for(j=0;j<3;j++)
        tmr_channel_value_set(timer[i],ch[i==1?2-j:j],(uint32_t)(duty[j]*PERIOD));
}
void at32_stop(unsigned i) {
    static const float low[3]={0.f,0.f,0.f};
    if(running) at32_pwm(i,low);
}
static void setup_timer(tmr_type *t) {
    tmr_output_config_type o;
    unsigned j;
    tmr_reset(t);
    tmr_base_init(t,PERIOD,0);
    tmr_cnt_dir_set(t,TMR_COUNT_TWO_WAY_1);
    tmr_output_default_para_init(&o);
    o.oc_mode=TMR_OUTPUT_CONTROL_PWM_MODE_A;
    o.oc_output_state=TRUE;
    for(j=0;j<3;j++) {
        tmr_output_channel_config(t,ch[j],&o);
        tmr_channel_value_set(t,ch[j],0);
        tmr_output_channel_buffer_enable(t,ch[j],TRUE);
    }
    if(t==TMR1) {
        /* Rising OC4 on upcount, once per PWM cycle near all-low. */
        o.oc_mode=TMR_OUTPUT_CONTROL_PWM_MODE_B;
        o.oc_output_state=FALSE;
        tmr_output_channel_config(t,TMR_SELECT_CHANNEL_4,&o);
        tmr_channel_value_set(t,TMR_SELECT_CHANNEL_4,ADC_TRIGGER_TICKS);
        tmr_primary_mode_select(t,TMR_PRIMARY_SEL_C4ORAW);
    }
    if(t!=TMR2) tmr_output_enable(t,TRUE);
}
static int setup_adc(adc_type *a,unsigned n) {
    unsigned j,timeout=500000;
    adc_base_config_type b;
    adc_base_default_para_init(&b);
    b.sequence_mode=TRUE;
    adc_base_config(a,&b);
    adc_preempt_channel_length_set(a,AXES);
    for(j=0;j<AXES;j++)
        adc_preempt_channel_set(a,inputs[n][j],(uint8_t)(j+1),ADC_SAMPLETIME_28_5);
    adc_enable(a,TRUE);
    wk_delay_ms(1);
    adc_calibration_init(a);
    while(adc_calibration_init_status_get(a)) if(!--timeout) return 0;
    adc_calibration_start(a);
    while(adc_calibration_status_get(a)) if(!--timeout) return 0;
    return 1;
}
int at32_start(void) {
    unsigned j;
    if(system_core_clock!=TIMER_CLOCK_HZ) return 0;
    crm_periph_clock_enable(CRM_TMR1_PERIPH_CLOCK,TRUE);
    crm_periph_clock_enable(CRM_TMR2_PERIPH_CLOCK,TRUE);
    crm_periph_clock_enable(CRM_TMR8_PERIPH_CLOCK,TRUE);
    crm_periph_clock_enable(CRM_ADC1_PERIPH_CLOCK,TRUE);
    crm_periph_clock_enable(CRM_ADC2_PERIPH_CLOCK,TRUE);
    crm_adc_clock_div_set(CRM_ADC_DIV_6);
    pin_mode(GPIOC,GPIO_PINS_10|GPIO_PINS_11|GPIO_PINS_12,GPIO_MODE_INPUT);
    /* PB2, PA3, PC3 remain analog inputs on duplicate nFAULT nets. */
    for(j=0;j<AXES;j++) setup_timer(timer[j]);
    adc_combine_mode_select(ADC_PREEMPT_SMLT_ONLY_MODE);
    if(!setup_adc(ADC1,0)||!setup_adc(ADC2,1)) return 0;
    sensors_start();
    if(FOC_OUTPUT_MASK&1u) pin_mode(GPIOA,7,GPIO_MODE_MUX);
    if(FOC_OUTPUT_MASK&2u) pin_mode(GPIOA,7u<<8,GPIO_MODE_MUX);
    if(FOC_OUTPUT_MASK&4u) pin_mode(GPIOC,7u<<6,GPIO_MODE_MUX);
    CoreDebug->DEMCR|=CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT=0; DWT->CTRL|=1u;
    adc_flag_clear(ADC1,ADC_PCCE_FLAG);
    adc_interrupt_enable(ADC1,ADC_PCCE_INT,TRUE);
    nvic_irq_enable(ADC1_2_IRQn,2,0);
    adc_preempt_conversion_trigger_set(ADC1,ADC12_PREEMPT_TRIG_TMR1TRGOUT,TRUE);
    running=1;
    /* Same timer clock; measure the small initial start skew on hardware. */
    __disable_irq();
    TMR2->ctrl1_bit.tmren=1;
    TMR8->ctrl1_bit.tmren=1;
    TMR1->ctrl1_bit.tmren=1;
    __enable_irq();
    return 1;
}
void ADC1_2_IRQHandler(void) {
    uint32_t start=DWT->CYCCNT,elapsed;
    unsigned j;
    if(!adc_flag_get(ADC1,ADC_PCCE_FLAG)) return;
    adc_flag_clear(ADC1,ADC_PCCE_FLAG);
    rem+=start-prev_cycle; prev_cycle=start;
    board_stats.now_us+=rem/(TIMER_CLOCK_HZ/1000000u);
    rem%=TIMER_CLOCK_HZ/1000000u;
    board_stats.interrupts++;
    for(j=0;j<AXES;j++) {
        axis_io[j].raw[0]=adc_preempt_conversion_data_get(ADC1,(adc_preempt_channel_type)j);
        axis_io[j].raw[1]=adc_preempt_conversion_data_get(ADC2,(adc_preempt_channel_type)j);
    }
    board_sample(board_stats.now_us);
    sensor_schedule(board_stats.now_us);
    elapsed=DWT->CYCCNT-start;
    if(elapsed>board_stats.max_cycles) board_stats.max_cycles=elapsed;
    if(elapsed>=TIMER_CLOCK_HZ/CONTROL_HZ) {
        board_stats.overrun++;
        for(j=0;j<AXES;j++) motor_trip(&motors[j],F_TIMING);
    }
}
