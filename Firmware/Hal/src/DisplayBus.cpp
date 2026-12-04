#include "DisplayBus.h"
#include "Spi.h"
#include "SpiPins.h"
#include "Pin.h"
#include "benchmark_timer.h"

#include "stm32h7xx_hal.h"
#include "stm32h7xx_ll_rcc.h"

#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

#include <cstdio>

#define BUS_SPI             ((SPI_TypeDef *)regs)

#define PACE_TIM            TIM7
#define PACE_DMA_STREAM     DMA2_Stream0
#define PACE_DMA_IRQn       DMA2_Stream0_IRQn

// the TM1638 limit, and fine for the other two. 200MHz / 256 = 781kHz on SPI1 to 3
#define BUS_MAX_HZ          1000000U

// ES0445: disabling the SPI right at end of transfer can truncate the last clock.
// This also covers the TM1638 last-clock-to-strobe time (1us) and its wait before
// a key read (1us).
#define BUS_HOLD_NS         1300

#define BUS_TIMEOUT_MS      100

// longest pacing period, benchmark_timer_wait_ns() overflows a little above this
#define PACE_MAX_US         10000U

static DMA_HandleTypeDef hdma;

static GPIO_TypeDef *gpio_port(const Pin& pin)
{
    // the GPIO ports are evenly spaced
    return (GPIO_TypeDef *)(GPIOA_BASE + (pin.get_gpioport() - 'A') * (GPIOB_BASE - GPIOA_BASE));
}

DisplayBus *DisplayBus::instances[SpiPins::N_SPI] {};

static SPI_TypeDef *peripheral(int spi)
{
    SPI_TypeDef *const p[SpiPins::N_SPI] {SPI1, SPI2, SPI3, SPI4, SPI5, SPI6};
    return p[spi - 1];
}

static void enable_clock(int spi)
{
    switch(spi) {
        case 1: __HAL_RCC_SPI1_CLK_ENABLE(); break;
        case 2: __HAL_RCC_SPI2_CLK_ENABLE(); break;
        case 3: __HAL_RCC_SPI3_CLK_ENABLE(); break;
        case 4: __HAL_RCC_SPI4_CLK_ENABLE(); break;
        case 5: __HAL_RCC_SPI5_CLK_ENABLE(); break;
        case 6: __HAL_RCC_SPI6_CLK_ENABLE(); break;
    }
}

static uint32_t kernel_clock(int spi)
{
    if(spi <= 3) return LL_RCC_GetSPIClockFreq(LL_RCC_SPI123_CLKSOURCE);
    if(spi <= 5) return LL_RCC_GetSPIClockFreq(LL_RCC_SPI45_CLKSOURCE);
    return LL_RCC_GetSPIClockFreq(LL_RCC_SPI6_CLKSOURCE);
}

// checks a configured pin can be this SPI signal, without allocating it
static bool check_pin(const std::string& name, SpiPins::Role role, char& port, uint16_t& pin)
{
    const char *signal = role == SpiPins::SCK ? "clock (SCK)" : "data (MOSI)";
    size_t pos;
    if(!Pin::parse_pin(name, port, pin, pos) || !SpiPins::is_valid(role, port, pin)) {
        printf("ERROR: DisplayBus: %s is not an SPI %s pin. Valid pins: %s\n",
               name.c_str(), signal, SpiPins::list(role).c_str());
        return false;
    }
    if(name.find('!', pos + 1) != std::string::npos) {
        printf("ERROR: DisplayBus: the SPI %s pin %s cannot be inverted\n", signal, name.c_str());
        return false;
    }
    return true;
}

DisplayBus *DisplayBus::attach(const std::string& sck, const std::string& mosi, int max_bits,
                               bool open_drain, bool exclusive)
{
    // only called while modules are being configured, which is single threaded
    char sck_port, mosi_port;
    uint16_t sck_num, mosi_num;
    if(!check_pin(sck, SpiPins::SCK, sck_port, sck_num)) return nullptr;
    if(!check_pin(mosi, SpiPins::MOSI, mosi_port, mosi_num)) return nullptr;

    // the SPIs that have both pins, and can send frames this large
    bool candidate[SpiPins::N_SPI + 1] {};
    bool same_spi = false, usable = false;
    for (int n = 1; n <= SpiPins::N_SPI; ++n) {
        if(SpiPins::alternate_function(n, SpiPins::SCK, sck_port, sck_num) < 0
           || SpiPins::alternate_function(n, SpiPins::MOSI, mosi_port, mosi_num) < 0) continue;
        same_spi = true;
        candidate[n] = max_bits <= 16 || IS_SPI_HIGHEND_INSTANCE(peripheral(n));
        usable = usable || candidate[n];
    }
    if(!same_spi) {
        printf("ERROR: DisplayBus: %s and %s are not on the same SPI. SCK pins: %s MOSI pins: %s\n",
               sck.c_str(), mosi.c_str(), SpiPins::list(SpiPins::SCK).c_str(), SpiPins::list(SpiPins::MOSI).c_str());
        return nullptr;
    }
    if(!usable) {
        printf("ERROR: DisplayBus: this display needs %d bit frames, which only SPI1, 2 and 3 can send, %s and %s are not on one of those\n",
               max_bits, sck.c_str(), mosi.c_str());
        return nullptr;
    }

    // join the bus already on exactly these pins
    for (int n = 1; n <= SpiPins::N_SPI; ++n) {
        DisplayBus *bus = instances[n - 1];
        if(bus == nullptr || !candidate[n]) continue;
        if(bus->sck_pin->get_gpioport() == sck_port && bus->sck_pin->get_gpiopin() == sck_num
           && bus->mosi_pin->get_gpioport() == mosi_port && bus->mosi_pin->get_gpiopin() == mosi_num) {
            return bus->join(open_drain, exclusive) ? bus : nullptr;
        }
    }

    // allocating them reports black listed pins and pins used by something else
    Pin *s = new Pin(), *m = new Pin();
    bool got_sck = s->from_string(sck);
    if(!got_sck || !m->from_string(mosi)) {
        if(got_sck) s->deinit();
        delete s;
        delete m;
        return nullptr;
    }

    for (int n = 1; n <= SpiPins::N_SPI; ++n) {
        if(!candidate[n] || instances[n - 1] != nullptr) continue;

        DisplayBus *bus = new DisplayBus(n);
        bus->sck_pin = s;
        bus->mosi_pin = m;
        bus->sck_af = SpiPins::alternate_function(n, SpiPins::SCK, sck_port, sck_num);
        bus->mosi_af = SpiPins::alternate_function(n, SpiPins::MOSI, mosi_port, mosi_num);
        if(!bus->setup()) {
            delete bus;
            continue;
        }
        instances[n - 1] = bus;
        bus->join(open_drain, exclusive);
        return bus;
    }

    printf("ERROR: DisplayBus: no SPI is free for %s and %s\n", sck.c_str(), mosi.c_str());
    s->deinit();
    m->deinit();
    delete s;
    delete m;
    return nullptr;
}

bool DisplayBus::join(bool od, bool excl)
{
    if(users > 0 && (excl || exclusive)) {
        printf("ERROR: DisplayBus: a display without a select pin cannot share the SPI bus\n");
        return false;
    }

    ++users;
    exclusive = excl;
    if(od && !open_drain) {
        open_drain = true;
        set_data_pin();
    }
    return true;
}

bool DisplayBus::setup()
{
    regs = peripheral(spi_number);

    // smallest divider (2 to 256) that is slow enough
    uint32_t source = kernel_clock(spi_number);
    while(prescaler < 7 && (source >> (prescaler + 1)) > BUS_MAX_HZ) ++prescaler;
    uint32_t hz = source >> (prescaler + 1);
    if(hz == 0 || hz > BUS_MAX_HZ) {
        printf("ERROR: DisplayBus: SPI%d clock of %lu hz is not usable\n", spi_number, hz);
        return false;
    }

    mutex = xSemaphoreCreateMutex();
    done = xSemaphoreCreateBinary();
    // reserve last, it cannot be undone
    if(mutex == nullptr || done == nullptr || !SPI::reserve(spi_number)) {
        if(mutex != nullptr) vSemaphoreDelete((SemaphoreHandle_t)mutex);
        if(done != nullptr) vSemaphoreDelete((SemaphoreHandle_t)done);
        return false;
    }

    enable_clock(spi_number);

    // set the format before handing the pins to the SPI so they start at a known level
    if(!begin(8, 0, false)) return false;
    end();

    GPIO_InitTypeDef gpio{0};
    gpio.Pin = 1 << sck_pin->get_gpiopin();
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_MEDIUM;
    gpio.Alternate = sck_af;
    HAL_GPIO_Init(gpio_port(*sck_pin), &gpio);
    set_data_pin();

    printf("DEBUG: DisplayBus: SPI%d at %lu hz, SCK %s, MOSI %s\n", spi_number, hz,
           sck_pin->to_string().c_str(), mosi_pin->to_string().c_str());
    return true;
}

void DisplayBus::set_data_pin()
{
    GPIO_InitTypeDef gpio{0};
    gpio.Pin = 1 << mosi_pin->get_gpiopin();
    // no internal pull in open drain mode: it would pull towards 3.3V against the
    // external 5V pullup
    gpio.Mode = open_drain ? GPIO_MODE_AF_OD : GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_MEDIUM;
    gpio.Alternate = mosi_af;
    HAL_GPIO_Init(gpio_port(*mosi_pin), &gpio);
}

bool DisplayBus::begin(int bits, int mode, bool lsb_first)
{
    if(xSemaphoreTake((SemaphoreHandle_t)mutex, pdMS_TO_TICKS(BUS_TIMEOUT_MS)) != pdTRUE) return false;

    // the configuration registers may only be written while disabled
    BUS_SPI->CR1 &= ~SPI_CR1_SPE;
    BUS_SPI->CR1 = SPI_CR1_SSI; // must be high before MASTER is set with software NSS

    // CRC is unused but ES0445 wants CRCSIZE no smaller than the data size
    BUS_SPI->CFG1 = (prescaler << SPI_CFG1_MBR_Pos)
                    | ((uint32_t)(bits - 1) << SPI_CFG1_CRCSIZE_Pos)
                    | ((uint32_t)(bits - 1) << SPI_CFG1_DSIZE_Pos);

    // AFCNTR keeps driving SCK while disabled, so it never floats between transfers
    BUS_SPI->CFG2 = SPI_CFG2_AFCNTR | SPI_CFG2_SSM | SPI_CFG2_MASTER
                    | SPI_CFG2_COMM // both bits set is 1 line half duplex
                    | (lsb_first ? SPI_CFG2_LSBFRST : 0)
                    | ((mode & 2) ? SPI_CFG2_CPOL : 0)
                    | ((mode & 1) ? SPI_CFG2_CPHA : 0);
    return true;
}

void DisplayBus::end()
{
    xSemaphoreGive((SemaphoreHandle_t)mutex);
}

// n is the number of frames, 0 means no limit (used by the paced transfer)
void DisplayBus::start(size_t n, bool rx)
{
    BUS_SPI->IFCR = SPI_IFCR_EOTC | SPI_IFCR_TXTFC | SPI_IFCR_UDRC | SPI_IFCR_OVRC | SPI_IFCR_MODFC | SPI_IFCR_SUSPC;
    BUS_SPI->CR1 = SPI_CR1_SSI | (rx ? 0 : SPI_CR1_HDDIR);
    BUS_SPI->CR2 = n;
    BUS_SPI->CR1 |= SPI_CR1_SPE;
}

bool DisplayBus::wait_for(uint32_t flag)
{
    // a frame takes about 62us at most, so this only expires if something is broken
    TickType_t st = xTaskGetTickCount();
    while((BUS_SPI->SR & flag) == 0) {
        if((xTaskGetTickCount() - st) > pdMS_TO_TICKS(BUS_TIMEOUT_MS)) return false;
    }
    return true;
}

bool DisplayBus::finish(bool ok)
{
    benchmark_timer_wait_ns(BUS_HOLD_NS);
    BUS_SPI->CR1 &= ~SPI_CR1_SPE; // also flushes the FIFOs
    BUS_SPI->IFCR = SPI_IFCR_EOTC | SPI_IFCR_TXTFC;
    if(!ok) printf("ERROR: DisplayBus: SPI transfer failed\n");
    return ok;
}

bool DisplayBus::write(const uint8_t *data, size_t n)
{
    if(n == 0 || n > 0xFFFF) return false;

    start(n, false);
    BUS_SPI->CR1 |= SPI_CR1_CSTART;

    bool ok = true;
    for (size_t i = 0; ok && i < n; ++i) {
        ok = wait_for(SPI_SR_TXP);
        // byte access, so exactly one frame goes into the FIFO
        if(ok) *(volatile uint8_t *)&BUS_SPI->TXDR = data[i];
    }

    return finish(ok && wait_for(SPI_SR_EOT));
}

bool DisplayBus::read(uint8_t *data, size_t n)
{
    if(n == 0 || n > 0xFFFF) return false;

    start(n, true);
    // with a transfer size set the master stops the clock by itself after n frames
    BUS_SPI->CR1 |= SPI_CR1_CSTART;

    bool ok = true;
    for (size_t i = 0; ok && i < n; ++i) {
        // RXP is raised per frame as the FIFO threshold is one frame
        ok = wait_for(SPI_SR_RXP);
        if(ok) data[i] = *(volatile uint8_t *)&BUS_SPI->RXDR;
    }

    return finish(ok && wait_for(SPI_SR_EOT));
}

static void dma_complete(DMA_HandleTypeDef *h)
{
    static_cast<DisplayBus *>(h->Parent)->dma_done(true);
}

static void dma_error(DMA_HandleTypeDef *h)
{
    static_cast<DisplayBus *>(h->Parent)->dma_done(false);
}

void DisplayBus::dma_done(bool ok)
{
    dma_ok = ok;
    BaseType_t woken = pdFALSE;
    xSemaphoreGiveFromISR((SemaphoreHandle_t)done, &woken);
    portYIELD_FROM_ISR(woken);
}

extern "C" void DMA2_Stream0_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&hdma);
}

bool DisplayBus::write_paced(const uint32_t *frames, size_t n, uint32_t period_us)
{
    if(n == 0 || n > 0xFFFF || period_us < 2 || period_us > PACE_MAX_US) return false;

    if(!dma_ready) {
        __HAL_RCC_DMA2_CLK_ENABLE();
        __HAL_RCC_TIM7_CLK_ENABLE();

        // The DMA request comes from the timer, not from the SPI: every timer
        // update moves one word into the transmit register, which sends one frame.
        hdma.Instance                 = PACE_DMA_STREAM;
        hdma.Init.Request             = DMA_REQUEST_TIM7_UP;
        hdma.Init.Direction           = DMA_MEMORY_TO_PERIPH;
        hdma.Init.PeriphInc           = DMA_PINC_DISABLE;
        hdma.Init.MemInc              = DMA_MINC_ENABLE;
        hdma.Init.PeriphDataAlignment = DMA_PDATAALIGN_WORD;
        hdma.Init.MemDataAlignment    = DMA_MDATAALIGN_WORD;
        hdma.Init.Mode                = DMA_NORMAL;
        hdma.Init.Priority            = DMA_PRIORITY_LOW;
        hdma.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;
        if(HAL_DMA_Init(&hdma) != HAL_OK) return false;
        hdma.Parent = this;
        hdma.XferCpltCallback = dma_complete;
        hdma.XferErrorCallback = dma_error;

        // lowest priority that may still call FreeRTOS, well below the step interrupts
        NVIC_SetPriority(PACE_DMA_IRQn, configLIBRARY_LOWEST_INTERRUPT_PRIORITY);
        NVIC_EnableIRQ(PACE_DMA_IRQn);

        // count microseconds. APB1 timers run at twice PCLK1
        PACE_TIM->CR1 = TIM_CR1_URS; // only overflow requests DMA, not the UG below
        PACE_TIM->PSC = (HAL_RCC_GetPCLK1Freq() * 2) / 1000000U - 1;
        dma_ready = true;
    }

    SCB_CleanDCache_by_Addr((uint32_t *)frames, (n * sizeof(uint32_t) + 31) & ~31U);

    PACE_TIM->ARR = period_us - 1;
    PACE_TIM->EGR = TIM_EGR_UG; // load the prescaler and zero the count
    PACE_TIM->SR = 0;

    start(0, false);
    BUS_SPI->CR1 |= SPI_CR1_CSTART; // the master waits while the FIFO is empty

    xSemaphoreTake((SemaphoreHandle_t)done, 0); // clear any stale signal
    dma_ok = false;
    bool ok = HAL_DMA_Start_IT(&hdma, (uint32_t)frames, (uint32_t)&BUS_SPI->TXDR, n) == HAL_OK;
    if(ok) {
        PACE_TIM->DIER = TIM_DIER_UDE;
        PACE_TIM->CR1 |= TIM_CR1_CEN;
        TickType_t tmo = pdMS_TO_TICKS((n * period_us) / 1000 + BUS_TIMEOUT_MS);
        ok = xSemaphoreTake((SemaphoreHandle_t)done, tmo) == pdTRUE && dma_ok;
        PACE_TIM->DIER = 0;
        PACE_TIM->CR1 &= ~TIM_CR1_CEN;
        if(!ok) HAL_DMA_Abort(&hdma);
    }

    // DMA is done when the last word is in the FIFO, wait for it to leave the wire
    ok = ok && wait_for(SPI_SR_TXC);
    ok = finish(ok);
    // the receiver needs its full time for the last frame too
    benchmark_timer_wait_ns(period_us * 1000);
    return ok;
}
