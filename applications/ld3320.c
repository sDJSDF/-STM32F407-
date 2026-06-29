/*
 * ld3320.c - LD3320 SPI version (based on STM32 reference driver)
 * SCK→PG7  MISO→PB15  MOSI→PB14  CS→PA8  RST→PA0  IRQ→PG6
 * Crystal: 22.1184MHz
 *
 * Register init sequence from official STM32 LD3320 example (LDChip.c)
 * Adapted from parallel mode → SPI mode.
 * SPI protocol: byte1=0x04(write)/0x05(read), byte2=reg_addr, byte3=data
 */
#include "ld3320.h"

/* ===== PLL for 22.1184MHz crystal (official formula) ===== */
#define CLK_IN       22.1184f
#define LD_PLL_11    ((uint8_t)((CLK_IN/2.0f)-1))          /* ≈10 */
#define LD_PLL_ASR_19 ((uint8_t)(CLK_IN*32.0f/(LD_PLL_11+1)-0.51f)) /* ≈63=0x3F */
#define LD_PLL_ASR_1B 0x48
#define LD_PLL_ASR_1D 0x1F
#define MIC_VOL      0x5F  /* max safe gain for furthest distance */

/* ===== GPIO ===== */
#define B_CS  8
#define B_RST 0
#define B_SCK 7
#define B_MOS 14
#define B_MISO 15

/* ===== Hardware helpers ===== */
static void cs_l(void){  GPIOA->BSRR=(1U<<(16+B_CS)); }
static void cs_h(void){  GPIOA->BSRR=(1U<<B_CS); }
static void sck_l(void){ GPIOG->BSRR=(1U<<(16+B_SCK)); }
static void sck_h(void){ GPIOG->BSRR=(1U<<B_SCK); }
static void mosi_l(void){GPIOB->BSRR=(1U<<(16+B_MOS)); }
static void mosi_h(void){GPIOB->BSRR=(1U<<B_MOS); }
static int  miso_r(void){return (GPIOB->IDR>>B_MISO)&1; }

static void dly(void){ for(volatile int i=0;i<100;i++) __asm("nop"); }

/* ===== SPI byte (mode 0) ===== */
static uint8_t spi8(uint8_t out)
{
    uint8_t rx=0;
    for(int i=7;i>=0;i--){
        if(out&(1<<i)) mosi_h(); else mosi_l();
        dly();
        sck_h(); dly();
        if(miso_r()) rx|=(1<<i);
        sck_l(); dly();
    }
    return rx;
}

/* ===== Register access (SPI: 0x04=write, 0x05=read) ===== */
static void ld_wr(uint8_t reg, uint8_t val)
{
    cs_l();
    spi8(0x04); spi8(reg); spi8(val);
    cs_h();
}

static uint8_t ld_rd(uint8_t reg)
{
    uint8_t v;
    cs_l();
    spi8(0x05); spi8(reg); v=spi8(0x00);
    cs_h();
    return v;
}

/* ===== Delay (from STM32 ref) ===== */
static void ld_delay(uint8_t n)
{
    for(int j=0;j<5;j++)
        for(int i=0;i<n;i++)
            rt_thread_mdelay(1);
}

/* ===== Reset (from STM32 ref) ===== */
static void ld_reset(void)
{
    GPIOA->BSRR=(1U<<B_RST);        /* RST high */
    rt_thread_mdelay(10);
    GPIOA->BSRR=(1U<<(16+B_RST));   /* RST low */
    rt_thread_mdelay(10);
    GPIOA->BSRR=(1U<<B_RST);        /* RST high */
    rt_thread_mdelay(10);
    cs_l();
    rt_thread_mdelay(10);
    cs_h();
    rt_thread_mdelay(10);
}

/* ===== Check busy (from STM32 ref) ===== */
static int ld_is_busy(void)
{
    for(int j=0;j<20;j++){
        if(ld_rd(0xB2)==0x21) return 1;
        rt_thread_mdelay(10);
    }
    return 0;
}

static uint8_t nAsrStatus=0;
#define LD_ASR_NONE     0
#define LD_ASR_RUNING   1
#define LD_ASR_FOUNDOK  0x10
#define LD_ASR_FOUNDZERO 0x11
#define LD_ASR_ERROR    0x31

/* ===== Common init (from STM32 ref LDChip.c) ===== */
static void ld_init_common(void)
{
    ld_rd(0x06);
    ld_wr(0x17,0x35); rt_thread_mdelay(10);
    ld_rd(0x06);

    ld_wr(0x89,0x03); rt_thread_mdelay(5);
    ld_wr(0xCF,0x43); rt_thread_mdelay(5);
    ld_wr(0xCB,0x02);

    /* PLL */
    ld_wr(0x11,LD_PLL_11);
    ld_wr(0x1E,0x00);
    ld_wr(0x19,LD_PLL_ASR_19);
    ld_wr(0x1B,LD_PLL_ASR_1B);
    ld_wr(0x1D,LD_PLL_ASR_1D);
    rt_thread_mdelay(10);

    ld_wr(0xCD,0x04);
    ld_wr(0x17,0x4C);          /* NOT commented out in STM32 version! */
    rt_thread_mdelay(5);
    ld_wr(0xB9,0x00);
    ld_wr(0xCF,0x4F);
    ld_wr(0x6F,0xFF);
}

/* ===== ASR init (from STM32 ref) ===== */
static void ld_init_asr(void)
{
    ld_init_common();

    ld_wr(0xBD,0x00);
    ld_wr(0x17,0x48);
    rt_thread_mdelay(10);

    ld_wr(0x3C,0x80);  ld_wr(0x3E,0x07);
    ld_wr(0x38,0xFF);  ld_wr(0x3A,0x07);
    ld_wr(0x40,0x00);  ld_wr(0x42,0x08);
    ld_wr(0x44,0x00);  ld_wr(0x46,0x08);
    rt_thread_mdelay(1);
}

/* ===== Load keywords (natural spoken Chinese) ===== */
static int ld_load_kw(void)
{
    const char *kw[]={
        "kai ji","guan ji",
        "sheng dang","jiang yi dang","ting zhi",
        "di yi dang","di er dang","di san dang",
        "jin ru wen kong mo shi","jin ru shou dong mo shi",
        "jin ru zhi neng mo shi","jin ru yu yin mo shi",
        "tui chu wen kong mo shi","tui chu shou dong mo shi",
        "tui chu zhi neng mo shi","tui chu yu yin mo shi",
        "di su"          /* 16: alt for jiang yi dang (code 3) */
    };
    const uint8_t codes[]={0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15, 3};
    #define KW_COUNT 17

    for(int k=0;k<KW_COUNT;k++){
        if(!ld_is_busy()){
            rt_kprintf("ld3320: busy timeout kw%d\n",k);
            return -1;
        }
        ld_wr(0xC1,codes[k]);
        ld_wr(0xC3,0x00);
        ld_wr(0x08,0x04); rt_thread_mdelay(1);
        ld_wr(0x08,0x00); rt_thread_mdelay(1);

        uint8_t len=0;
        for(;kw[k][len]&&len<79;len++)
            ld_wr(0x05,(uint8_t)kw[k][len]);

        ld_wr(0xB9,len);
        ld_wr(0xB2,0xFF);
        ld_wr(0x37,0x04);
        ld_wr(0x37,0x04);   /* TWICE (from STM32 ref) */
        rt_thread_mdelay(8); /* give chip time between keywords */
    }
    rt_kprintf("ld3320: %d kw loaded\n",KW_COUNT);
    return 0;
}

/* ===== Start ASR (from STM32 ref) ===== */
static int ld_asr_run(void)
{
    ld_wr(0x35,MIC_VOL);      /* mic volume */
    ld_wr(0x1C,0x09);         /* ADC: enable */
    ld_wr(0xBD,0x20);         /* ASR mode */
    ld_wr(0x08,0x01); rt_thread_mdelay(1);
    ld_wr(0x08,0x00); rt_thread_mdelay(1);

    if(!ld_is_busy()) return 0;  /* chip not ready */

    /* VAD: high gain + high digital threshold = long range + noise rejection */
    ld_wr(0xB3,0x0A);         /* voice start threshold (balanced for distance) */
    ld_wr(0xB4,0x08);         /* start confirm frames */
    ld_wr(0xB5,0x30);         /* end silence: wait longer for multi-syllable phrases */
    ld_wr(0xB6,0x48);         /* max speech: enough for \"tui chu zhi neng mo shi\" */

    ld_wr(0xB2,0xFF);
    ld_wr(0x37,0x06);
    ld_wr(0x37,0x06);         /* TWICE */
    rt_thread_mdelay(10);      /* let ASR engine stabilize */
    ld_wr(0x1C,0x0B);         /* switch to mic input */
    ld_wr(0x29,0x10);         /* enable interrupt */
    ld_wr(0xBD,0x00);
    return 1;
}

/* ===== Full ASR start sequence (from STM32 ref RunASR) ===== */
void ld3320_restart(void)
{
    for(int i=0;i<5;i++){
        ld_init_asr();
        ld_delay(50);   /* 250ms, minimum reliable delay */
        if(ld_load_kw()==0){
            rt_thread_mdelay(10);
            if(ld_asr_run()==1){
                nAsrStatus=LD_ASR_RUNING;
                return;
            }
        }
        /* retry on failure */
        ld_reset();
        rt_thread_mdelay(50);
    }
    nAsrStatus = LD_ASR_NONE;  /* ensure poll() won't spin on dead chip */
    rt_kprintf("ld3320: restart failed after 5 tries\n");
}

/* ===== Poll (from STM32 ref ProcessInt0) ===== */
int ld3320_poll(void)
{
    if(nAsrStatus!=LD_ASR_RUNING) return VOICE_CMD_NONE;

    uint8_t v=ld_rd(0x2B);
    if(!(v&0x10)) return VOICE_CMD_NONE;

    ld_wr(0x29,0x00);
    ld_wr(0x02,0x00);

    if(ld_rd(0xB2)==0x21 && ld_rd(0xBF)==0x35){
        uint8_t cnt=ld_rd(0xBA);
        if(cnt>0 && cnt<=4){
            uint8_t r=ld_rd(0xC5);
            ld_wr(0x2B,0x00);
            ld_wr(0x1C,0x00);
            ld_wr(0x08,0x01);
            ld_wr(0x08,0x00);
            rt_kprintf("ld3320: result=%d\n",r);
            if(r < VOICE_CMD_COUNT){
                ld_asr_run();       /* quick re-arm ~50ms for fast response */
                return (int)r;
            }
            /* unknown code: quick re-arm */
        } else {
            /* noise: quick re-arm without keyword reload */
        }
        ld_wr(0x2B,0x00);
        ld_wr(0x1C,0x00);
        ld_wr(0x08,0x01);
        ld_wr(0x08,0x00);
        ld_asr_run();  /* ~50ms vs ~1300ms for full restart */
        return VOICE_CMD_NONE;
    }
    /* spurious interrupt: clear it so we don't loop forever */
    ld_wr(0x2B,0x00);
    ld_wr(0x1C,0x00);
    return VOICE_CMD_NONE;
}

/* ===== Init ===== */
int ld3320_init(void)
{
    rt_kprintf("ld3320: spi init (22.1184MHz xtal)...\n");

    /* GPIO */
    RCC->AHB1ENR|=RCC_AHB1ENR_GPIOAEN|RCC_AHB1ENR_GPIOBEN|RCC_AHB1ENR_GPIOGEN;

    /* PA8(CS), PA0(RST) → output */
    GPIOA->MODER&=~((3U<<(8*2))|(3U<<(0*2)));
    GPIOA->MODER|= (1U<<(8*2))|(1U<<(0*2));
    GPIOA->OSPEEDR|=(3U<<(8*2))|(3U<<(0*2));
    cs_h();

    /* PG7(SCK) → output, PG6(IRQ) → input pull-up */
    GPIOG->MODER&=~(3U<<(7*2));
    GPIOG->MODER|= (1U<<(7*2));
    GPIOG->OSPEEDR|=(3U<<(7*2));
    GPIOG->MODER&=~(3U<<(6*2));
    GPIOG->PUPDR&=~(3U<<(6*2));
    GPIOG->PUPDR|= (1U<<(6*2));
    sck_l();

    /* PB14(MOSI) → output, PB15(MISO) → input pull-up */
    GPIOB->MODER&=~((3U<<(14*2))|(3U<<(15*2)));
    GPIOB->MODER|= (1U<<(14*2));
    GPIOB->OSPEEDR|=(3U<<(14*2))|(3U<<(15*2));
    GPIOB->PUPDR&=~(3U<<(15*2));
    GPIOB->PUPDR|= (1U<<(15*2));
    mosi_l();

    /* Reset and check SPI */
    ld_reset();
    uint8_t v=ld_rd(0x06);
    rt_kprintf("ld3320: reg06=0x%02X\n",v);
    if(v==0xFF||v==0x00){
        rt_kprintf("ld3320: SPI FAIL - check power/wiring\n");
        return -1;
    }

    rt_kprintf("ld3320: SPI OK, starting ASR...\n");
    ld3320_restart();
    rt_kprintf("ld3320: ready\n");
    return 0;
}
