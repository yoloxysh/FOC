#include "at32f403a_407_wk_config.h"
#include "boards/foc_test_v1/board.h"
#include "wk_system.h"
#include <string.h>
extern void pin_mode(gpio_type *,uint16_t,gpio_mode_type);
static gpio_type *const cs_bank[AXES]={GPIOB,GPIOA,GPIOC};
static const uint16_t cs_pin[AXES]={GPIO_PINS_12,GPIO_PINS_7,GPIO_PINS_4};
static volatile unsigned busy;
static unsigned axis, next_axis, length, index_rx;
static uint8_t rx[6], started[AXES];
static uint32_t read_us;
void sensors_start(void) {
    spi_init_type spi;
    unsigned i;
    crm_periph_clock_enable(CRM_SPI2_PERIPH_CLOCK,TRUE);
    crm_periph_clock_enable(CRM_USART3_PERIPH_CLOCK,TRUE);
    for(i=0;i<AXES;i++) {
        gpio_bits_set(cs_bank[i],cs_pin[i]);
        pin_mode(cs_bank[i],cs_pin[i],GPIO_MODE_OUTPUT);
    }
    pin_mode(GPIOB,GPIO_PINS_3|GPIO_PINS_4|GPIO_PINS_5|GPIO_PINS_14,GPIO_MODE_INPUT);
    pin_mode(GPIOB,GPIO_PINS_13|GPIO_PINS_15|GPIO_PINS_10,GPIO_MODE_MUX);
    spi_default_para_init(&spi);
    spi.master_slave_mode=SPI_MODE_MASTER;
    spi.transmission_mode=SPI_TRANSMIT_FULL_DUPLEX;
    spi.clock_polarity=SPI_CLOCK_POLARITY_HIGH;
    spi.clock_phase=SPI_CLOCK_PHASE_2EDGE;
    spi.mclk_freq_division=SPI_MCLK_DIV_32;
    spi.cs_mode_selection=SPI_CS_SOFTWARE_MODE;
    spi_init(SPI2,&spi);
    spi_software_cs_internal_level_set(SPI2,SPI_SWCS_INTERNAL_LEVEL_HIGHT);
    spi_enable(SPI2,TRUE);
    spi_i2s_interrupt_enable(SPI2,SPI_I2S_RDBF_INT,TRUE);
    nvic_irq_enable(SPI2_I2S2EXT_IRQn,4,0);
    usart_init(USART3,115200,USART_DATA_8BITS,USART_STOP_1_BIT);
    usart_transmitter_enable(USART3,TRUE);
    usart_enable(USART3,TRUE);
    nvic_irq_enable(USART3_IRQn,7,0);
    wk_delay_ms(5);
}
/* At most one asynchronous transaction per sampling period. */
void sensor_schedule(uint32_t now) {
    unsigned j;
    if(busy) {
        if(now-read_us>1000u && busy==1u) {
            busy=2; board_stats.spi_errors++;
            axis_io[axis].feedback.angle_ok=0;
        }
        return;
    }
    for(j=0;j<AXES;j++) {
        axis=next_axis; next_axis=(next_axis+1)%AXES;
        if(!started[axis] || gpio_input_data_bit_read(GPIOB,(uint16_t)(GPIO_PINS_3<<axis))) {
            length=started[axis]?6:2;
            index_rx=0; read_us=now;
            busy=1;
            gpio_bits_reset(cs_bank[axis],cs_pin[axis]);
            spi_i2s_data_transmit(SPI2,length==2?0x16:0x46);
            break;
        }
    }
}
void SPI2_I2S2EXT_IRQHandler(void) {
    float a=0;
    int ok;
    AxisIO *s=&axis_io[axis];
    uint8_t v=(uint8_t)spi_i2s_data_receive(SPI2);
    if(!busy) return;
    rx[index_rx++]=v;
    if(index_rx<length) { spi_i2s_data_transmit(SPI2,0); return; }
    gpio_bits_set(cs_bank[axis],cs_pin[axis]);
    if(length==2) {
        started[axis]=(rx[1]&0x80u)!=0 && rx[1]!=0xffu;
        if(!started[axis]) board_stats.spi_errors++;
    } else {
        ok=kth_xy(rx,&a);
        /* Publish angle, timestamp and validity as one sample. */
        __disable_irq();
        if(ok && busy==1) {
            s->feedback.angle=a;
            s->feedback.encoder_us=read_us;
            s->feedback.angle_ok=1;
            s->frames++;
        } else {
            s->feedback.angle_ok=0;
            s->bad_frames++;
        }
        __enable_irq();
    }
    busy=0;
}
/* VOFA+ JustFloat: raw A, raw B, angle, status, latched faults per axis. */
static uint8_t packet[64];
static volatile unsigned pos=sizeof(packet);
void at32_monitor(void) {
    static uint32_t last, last_count;
    uint32_t ms=wk_timebase_get(),end=0x7f800000u;
    unsigned i, active;
    static float values[15];
    if(pos!=sizeof(packet) || ms-last<20u) return;
    last=ms;
    active=last_count!=board_stats.interrupts;
    last_count=board_stats.interrupts;
    for(i=0;i<AXES;i++) {
        const AxisIO *s=&axis_io[i];
        uint32_t valid,flags;
        /* Short coherent snapshot. No RTOS calls inside this section. */
        __disable_irq();
        valid=active && s->feedback.angle_ok && board_stats.now_us-s->feedback.encoder_us<=motors[i].cfg->timeout_us;
        flags=valid | ((uint32_t)(active && s->feedback.current_ok)<<1)
            | ((uint32_t)s->feedback.fault<<2) | ((uint32_t)(s->calibration.valid<0)<<3)
            | ((uint32_t)motors[i].io.has_high_z<<4) | ((uint32_t)(!active)<<5);
        values[i*5]=(float)s->raw[0];
        values[i*5+1]=(float)s->raw[1];
        values[i*5+2]=valid?s->feedback.angle:0.f;
        values[i*5+3]=(float)flags;
        values[i*5+4]=(float)motors[i].faults;
        __enable_irq();
    }
    memcpy(packet,values,sizeof(values)); memcpy(packet+60,&end,4);
    pos=0;
    usart_interrupt_enable(USART3,USART_TDBE_INT,TRUE);
}
void USART3_IRQHandler(void) {
    if(pos<sizeof(packet) && usart_flag_get(USART3,USART_TDBE_FLAG))
        usart_data_transmit(USART3,packet[pos++]);
    if(pos>=sizeof(packet)) usart_interrupt_enable(USART3,USART_TDBE_INT,FALSE);
}
