#include <stdio.h>
#include <stdint.h>

/* ==================== SHARED HARDWARE BLOCK (KEEP IDENTICAL ACROSS V1, V2, V3) ==================== */
#define LEDR        (*(volatile uint32_t *)0xFF200000) // LEDs
#define HEXDISP     (*(volatile uint32_t *)0xFF200020) // hex display
#define SW          (*(volatile uint32_t *)0xFF200040) // switches
#define UART_DATA   (*(volatile uint32_t *)0xFF201000) // uart data address
#define UART_CTRL   (*(volatile uint32_t *)0xFF201004) // uart control address

#define KEY_DATA    (*(volatile uint32_t *)0xFF200050) // push buttons
#define KEY_MASK    (*(volatile uint32_t *)0xFF200058)
#define KEY_EDGE    (*(volatile uint32_t *)0xFF20005C) // push-button edge capture

#define TMR_STATUS  (*(volatile uint32_t *)0xFF202000)
#define TMR_CONTROL (*(volatile uint32_t *)0xFF202004)
#define TMR_PERIODL (*(volatile uint32_t *)0xFF202008)
#define TMR_PERIODH (*(volatile uint32_t *)0xFF20200C)
#define TMR_SNAPL   (*(volatile uint32_t *)0xFF202010) /* counter snapshot */
#define TMR_SNAPH   (*(volatile uint32_t *)0xFF202014)

#define TICKS_PER_MS 100000u    /* interval timer counts at 100 MHz */

//-----------------------Timer Functions-----------------------------//
static volatile uint32_t ms_ticks = 0;
static uint32_t tick_last_hw = 0;
static uint32_t tick_carry   = 0;

static uint32_t hw_ticks(void)
{
    uint32_t lo, hi;
    TMR_SNAPL = 0;                  /* atomic snapshot */
    lo = TMR_SNAPL & 0xFFFFu;
    hi = TMR_SNAPH & 0xFFFFu;
    return ~((hi << 16) | lo);
}

static void timer_init(void)
{
    TMR_CONTROL = 0x8;              /* STOP before reprogramming */
    TMR_PERIODL = 0xFFFFu;          /* free-running */
    TMR_PERIODH = 0xFFFFu;
    TMR_STATUS  = 0x1;              /* clear stale TO flag */
    TMR_CONTROL = 0x6;              /* CONT | START, ITO off */

    tick_last_hw = hw_ticks();
    tick_carry   = 0;
}

static uint32_t millis(void) { return ms_ticks; }

static void tick_service(void)
{
    uint32_t now   = hw_ticks();
    uint32_t delta = (now - tick_last_hw) + tick_carry;
    tick_last_hw = now;
    ms_ticks    += delta / TICKS_PER_MS;
    tick_carry   = delta % TICKS_PER_MS;
}

//---------------------------UART Functions--------------------------//
static void putc_(char c)
{
    while (((UART_CTRL >> 16) & 0xFFFFu) == 0) { }
    UART_DATA = (uint32_t)(uint8_t)c;
}

static void puts_(const char *s) { while (*s) putc_(*s++); }

static void put_dec(uint32_t v)
{
    char b[11]; int i = 10; b[i] = 0;
    do { b[--i] = (char)('0' + v % 10u); v /= 10u; } while (v);
    puts_(&b[i]);
}

static void uart_send_kv(const char *s, uint32_t v)
{
    puts_(s);
    put_dec(v);
}

//--------------------------Hex Display Functions--------------------//
static const unsigned char SEG[10] = {
    0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F
};

static void show_hex(uint32_t v, uint32_t u)      /* HEX3..HEX0 */
{
    HEXDISP =  ((unsigned int)SEG[(v / 10) % 10] << 24)
             | ((unsigned int)SEG[ v       % 10] << 16)
             | ((uint32_t)SEG[(u / 10)     % 10] <<  8)
             | ((uint32_t)SEG[ u           % 10]);
}
/* ==================== END SHARED HARDWARE BLOCK ==================== */

//-------------------Non-Blocking UART Ring Buffer-------------------//
#define TX_BUFSIZE 512u
static char tx_buf[TX_BUFSIZE];
static volatile uint32_t tx_head = 0;
static volatile uint32_t tx_tail = 0;

static void nb_putc(char c)
{
    uint32_t next = (tx_head + 1u) % TX_BUFSIZE;
    if (next == tx_tail) return; /* never block if buffer is full */
    tx_buf[tx_head] = c;
    tx_head = next;
}

static void nb_puts(const char *s)
{
    while (*s) nb_putc(*s++);
}

static void nb_put_dec(uint32_t v)
{
    char b[11];
    int i = 10;
    b[i] = 0;
    do {
        b[--i] = (char)('0' + v % 10u);
        v /= 10u;
    } while (v);
    nb_puts(&b[i]);
}

static void nb_kv(const char *s, uint32_t v)
{
    nb_puts(s);
    nb_put_dec(v);
}

static void uart_drain(void)
{
    uint32_t space = (UART_CTRL >> 16) & 0xFFFFu;
    while (space > 0u && tx_head != tx_tail) {
        UART_DATA = (uint32_t)(uint8_t)tx_buf[tx_tail];
        tx_tail = (tx_tail + 1u) % TX_BUFSIZE;
        space--;
    }
}

/* ---- GIC: CPU interface (GICC) and distributor (GICD) ---- */
#define GICC_CTLR   (*(volatile uint32_t *)0xFFFEC100)   /* CPU interface on */
#define GICC_PMR    (*(volatile uint32_t *)0xFFFEC104)   /* priority mask     */
#define GICC_IAR    (*(volatile uint32_t *)0xFFFEC10C)   /* interrupt type    */
#define GICC_EOIR   (*(volatile uint32_t *)0xFFFEC110)   /* done with it      */
#define GICD_CTLR   (*(volatile uint32_t *)0xFFFED000)   /* distributor on    */
#define GICD_ISENABLER ((volatile uint32_t *)0xFFFED100) /* set-enable array  */
#define GICD_ICENABLER ((volatile uint32_t *)0xFFFED180) /* clear-enable array*/
#define GICD_ITARGETSR ((volatile uint8_t  *)0xFFFED800) /* one byte per IRQ  */

#define KEY_IRQ     73                              /* Pushbuttons IRQ on ARM A9 GIC */

// Forward declarations
void key_isr(void);
void irq_handler(void);

__asm__(
    ".section .vectors, \"ax\"  \n"
    "    B _start              \n"
    "    B .                   \n"
    "    B .                   \n"
    "    B .                   \n"
    "    B .                   \n"
    "    B .                   \n"
    "    B irq_handler         \n"
    "    B .                   \n"
    ".text                     \n"
);

__attribute__((interrupt)) void irq_handler(void)
{
    unsigned int id = GICC_IAR;   /* acknowledge: which interrupt? */

    if (id == KEY_IRQ)
        key_isr();                /* hand it to the driver */

    GICC_EOIR = id;               /* signal completion to the GIC */
}

void set_A9_IRQ_stack(void)
{
    __asm__ volatile (
        "MSR CPSR_c, #0xD2 \n"    /* IRQ mode, interrupts off */
        "LDR SP, =0x20000  \n"    /* safe unused stack address */
        "MSR CPSR_c, #0xD3 \n"    /* back to SVC mode */
    );
}

void config_GIC(void)
{
    GICC_PMR  = 0xFFFF;           /* allow every priority */
    GICD_CTLR = 1;                /* distributor on */
    GICC_CTLR = 1;                /* CPU interface on */
    GICD_ITARGETSR[KEY_IRQ] = 1;  /* route to CPU 0 */
    GICD_ISENABLER[KEY_IRQ / 32] = 1u << (KEY_IRQ % 32);
}

void enable_A9_interrupts(void)
{
    __asm__ volatile ("cpsie i");
}

//--------------------------Display State----------------------------//
uint16_t roundNum = 1;
uint32_t reactionTime = 0; // in hardware ticks
uint32_t tempTime = 0;

static void update_display(void)
{
    /* G3: HEX3-2 is reaction time of last press in hundredths of a second (capped at 99) */
    uint32_t hundredths = reactionTime / (10u * TICKS_PER_MS);
    if (hundredths > 99u) tempTime = 99u;
    else tempTime = hundredths;
    show_hex(tempTime, roundNum % 100u);
}

//---------------------------Event Queue Code---------------------//
#define EVENTQSIZE 16

typedef struct {
    unsigned int type;
    uint32_t stamp; /* full 32-bit hw_ticks() */
} event_t;

static volatile event_t eventQueue[EVENTQSIZE];
static volatile unsigned int eventHead = 0;      /* written ONLY by ISR */
static volatile unsigned int eventTail = 0;      /* written ONLY by main */
static volatile unsigned int eventDrops = 0;
static volatile unsigned int queueSize = 0;
static volatile unsigned int q_hwm = 0;

static void eventQueue_push(unsigned int type, uint32_t stamp)
{
    unsigned int next = (eventHead + 1) % EVENTQSIZE;
    if (next == eventTail) {
        eventDrops++;
        return;
    }

    queueSize++;
    if (queueSize > q_hwm) q_hwm = queueSize;

    eventQueue[eventHead].type  = type;
    eventQueue[eventHead].stamp = stamp;
    eventHead = next;
}

static int eventQueue_pop(event_t *out)
{
    if (eventHead == eventTail) return 0;
    out->type  = eventQueue[eventTail].type;
    out->stamp = eventQueue[eventTail].stamp;
    eventTail = (eventTail + 1) % EVENTQSIZE;

    if (queueSize > 0) queueSize--;

    return 1;
}

//------------------------Non Event Circular Queue Code---------------------------//
#define QSIZE 99

static volatile uint16_t queue[QSIZE];
static volatile uint32_t q_head = 0;
static volatile uint32_t q_tail = 0;
static volatile uint32_t dropped = 0;

static void queue_push(uint16_t button)
{
    uint32_t next = (q_head + 1) % QSIZE;
    if (next == q_tail) { dropped++; return; }
    queue[q_head] = button;
    q_head = next;
}

uint16_t queueOut = 0;
static int queue_pop(void)
{
    if (q_head == q_tail) return 0;
    queueOut = queue[q_tail];
    q_tail = (q_tail + 1) % QSIZE;
    return 1;
}

static void cleanQueue(void)
{
    while (queue_pop() != 0);
}

//------------------- Button ISR (Rule G5 / V2) -------------------//
void key_isr(void)
{
    unsigned int pressed = KEY_EDGE & 0xF;
    uint32_t timestamp = hw_ticks(); /* full timer resolution per spec */

    if (pressed) {
        eventQueue_push(pressed, timestamp);
        KEY_EDGE = pressed; // Clear edge capture register
    }
}

//------------------------LFSR (Fibonacci)-----------------------------//
uint16_t LFSRSeed = 0;

uint16_t lfsr_fib(uint16_t seed)
{
    uint16_t lfsr = seed;
    uint16_t bit;
    bit = ((lfsr >> 0) ^ (lfsr >> 2) ^ (lfsr >> 3) ^ (lfsr >> 5)) & 1u;
    lfsr = (lfsr >> 1) | (bit << 15);
    return lfsr;
}

//----------------------------Game State & Metrics------------------------//
typedef enum {
    STATE_IDLE = 0,
    STATE_PLAYBACK,
    STATE_INPUT,
    STATE_PAUSE,
    STATE_GAMEOVER
} game_state_t;

static volatile game_state_t gameState = STATE_IDLE;

static const char* stateName(game_state_t s)
{
    switch (s) {
        case STATE_IDLE:     return "IDLE";
        case STATE_PLAYBACK: return "PLAYBACK";
        case STATE_INPUT:    return "INPUT";
        case STATE_PAUSE:    return "PAUSE";
        case STATE_GAMEOVER: return "GAME_OVER";
        default:             return "UNKNOWN";
    }
}

uint32_t longestLoop = 0;
uint32_t in_lat_max  = 0; /* max input latency (ISR stamp -> input_task), hw_ticks */
uint32_t pb_err_max  = 0; /* max playback ON timing error vs 500 ms, hw_ticks */

static void logState(void)
{
    nb_puts("State: "); nb_puts(stateName(gameState));
    nb_puts("; Round: "); nb_put_dec(roundNum);
    nb_puts("; LastReact(ticks): "); nb_put_dec(reactionTime);
    nb_puts("; LongestLoop(ms): "); nb_put_dec(longestLoop);
    nb_putc('\n');
}

uint32_t maxReact = 0, sumReact = 0, totalPresses = 0, score = 0;

static void logGameover(void)
{
    uint32_t meanReact = (totalPresses > 0) ? (sumReact / totalPresses) : 0;
    nb_puts("GAME OVER - Score: "); nb_put_dec(score);
    nb_puts("; MeanReact(ticks): "); nb_put_dec(meanReact);
    nb_puts("; WorstReact(ticks): "); nb_put_dec(maxReact);
    nb_putc('\n');
}

static void initialize(void)
{
    KEY_EDGE = KEY_EDGE & 0xF;
    KEY_MASK = 0xF;              // Enable interrupts for keys 3-0
    LEDR = 0;

    timer_init();
    set_A9_IRQ_stack();
    config_GIC();
    enable_A9_interrupts();
}

//-------------------------Task structure------------------------------//
typedef struct {
    const char *name;
    void (*run)(void);          /* the function */

    unsigned int period;        /* ms; 0 = event-driven (ready when a press is queued) */
    unsigned int prio;          /* task priority */
    unsigned int next_release;  /* ms: when it should run next */

    unsigned int misses;        /* finished after its next release */
    unsigned int runs;
    uint32_t c_max;             /* worst execution time seen, hw timer counts */
    unsigned int lateness_max;  /* how late it started after its release, ms */
} task_t;

// Instantiate tasks
static void playback_task(void);
static void input_task(void);
static void display_task(void);
static void report_task(void);

#define LOAD_UNIT_ITERS 20000u  /* one unit; its length is measured, not chosen */
static unsigned int load_units = 0;
static void load_task(void);

// name, function, period, priority, next_release, misses, runs, c_max, lateness_max
static task_t tasks[5] = {
    { "playback", playback_task,  10u, 5, 0, 0, 0, 0, 0 },
    { "input",    input_task,      0u, 4, 0, 0, 0, 0, 0 },
    { "load",     load_task,     100u, 3, 0, 0, 0, 0, 0 },
    { "display",  display_task,  250u, 2, 0, 0, 0, 0, 0 },
    { "report",   report_task,   500u, 1, 0, 0, 0, 0, 0 },
};

//--------------------------------Scheduler----------------------//
static uint32_t hal_now(void) { return hw_ticks(); } /* full timer resolution for C_max */

static int task_ready(const task_t *t, unsigned int now_ms)
{
    if (t->period == 0u) return eventTail != eventHead; /* input: a press is queued */
    return (int)(now_ms - t->next_release) >= 0;       /* subtract, then look at the sign */
}

static int sched_pick(unsigned int now_ms)
{
    int i, best = -1;
    for (i = 0; i < 5; i++)
        if (task_ready(&tasks[i], now_ms) && (best < 0 || tasks[i].prio > tasks[best].prio))
            best = i;
    return best; /* -1: nobody is ready */
}

static void sched_run_one(int i)
{
    task_t *t = &tasks[i];
    unsigned int start_ms = ms_ticks;
    uint32_t t0 = hal_now(), c;
    unsigned int end_ms;

    if (t->period) {
        unsigned int late = start_ms - t->next_release;
        if (late > t->lateness_max) t->lateness_max = late;
    }

    t->run();
    t->runs++; /* run to completion */

    c = hal_now() - t0;
    if (c > t->c_max) t->c_max = c; /* Step 4: measure C in hw_ticks */
    end_ms = ms_ticks;

    if (t->period) {
        t->next_release += t->period;
        if ((int)(end_ms - t->next_release) >= 0) { /* finished after the next release */
            t->misses++;                            /* Step 8: count the miss ... */
            t->next_release = end_ms + t->period;   /* ... and re-anchor from now */
        }
    }
}

//---------------------------State Functions-------------------------//
uint32_t playback1 = 0, playback2 = 0;
uint32_t led_on_hw = 0;
uint32_t readStart = 0;
uint32_t readStartMs = 0;
uint32_t pauseStartMs = 0;
uint32_t gameoverTimeMs = 0;
int gameoverTicks = 0;
int gameover = 0;
uint16_t currRound = 1;
uint16_t gameSeed = 0;
int ledIsOn = 0;
int reads = 0;

static uint16_t get_seq_step(uint16_t seed, uint16_t step_idx)
{
    uint16_t s = seed;
    uint16_t k;
    for (k = 0; k < step_idx; k++) {
        s = lfsr_fib(s);
    }
    return (uint16_t)(1u << ((unsigned int)(s >> 12) % 4u));
}

static void triggerGameOver(void)
{
    LEDR = 0;
    gameoverTicks = 0;
    gameoverTimeMs = millis();
    gameState = STATE_GAMEOVER;
    logGameover();
}

static int checkGameStart(void)
{
    event_t ev;

    if (eventQueue_pop(&ev)) {
        /* G4: seeded with timer count at first press; non-zero guard for LFSR */
        gameSeed = (uint16_t)(ev.stamp & 0xFFFFu);
        if (gameSeed == 0) gameSeed = 0xACE1u;
        LFSRSeed = gameSeed;

        roundNum = 1;
        currRound = 1;
        reads = 0;
        score = 0;
        reactionTime = 0;
        maxReact = 0;
        sumReact = 0;
        totalPresses = 0;
        gameover = 0;
        ledIsOn = 0;

        while (eventQueue_pop(&ev)); // drain any bounce
        cleanQueue();

        /* G3: LEDR9 (0x200) on while playing sequence */
        LEDR = 0x200u;
        playback1 = millis() - 250u; // start first LED immediately on first playback tick
        playback2 = millis();
        gameState = STATE_PLAYBACK;
        return 1;
    }

    return 0;
}

static void giveSequence(void)
{
    if (gameState == STATE_PLAYBACK) {
        /* G3: keep LEDR9 on during playback */
        LEDR = 0x200u | (LEDR & 0x0Fu);

        if (currRound <= roundNum) {
            if (!ledIsOn && (millis() - playback1 >= 250u)) {
                uint16_t ledBit = get_seq_step(gameSeed, currRound);
                LEDR = 0x200u | ledBit;
                led_on_hw = hw_ticks();
                playback2 = millis();
                ledIsOn = 1;
            } else if (ledIsOn && (millis() - playback2 >= 500u)) {
                uint32_t elapsed_ticks = hw_ticks() - led_on_hw;
                uint32_t target_ticks = 500u * TICKS_PER_MS;
                uint32_t err = (elapsed_ticks >= target_ticks)
                                   ? (elapsed_ticks - target_ticks)
                                   : (target_ticks - elapsed_ticks);
                if (err > pb_err_max) pb_err_max = err;

                queue_push(LEDR & 0x0Fu);
                LEDR = 0x200u; /* 250 ms dark */
                playback1 = millis();
                ledIsOn = 0;
                currRound++;
            }
            return;
        }

        /* Sequence playback finished -> transition to player input */
        LEDR = 0x100u; /* G3: LEDR8 on while player's turn */
        readStart = hw_ticks();
        readStartMs = millis();
        reads = 0;
        gameState = STATE_INPUT;
        return;
    }

    if (gameState == STATE_INPUT) {
        /* G1: A light is on while its button is held */
        uint32_t held = KEY_DATA & 0x0Fu;
        LEDR = 0x100u | held;

        /* G2: 3-second timeout if no press */
        if (millis() - readStartMs >= 3000u) {
            triggerGameOver();
        }
        return;
    }

    if (gameState == STATE_PAUSE) {
        /* G2: 1 s pause between successful rounds */
        LEDR = 0;
        if (millis() - pauseStartMs >= 1000u) {
            roundNum++;
            currRound = 1;
            ledIsOn = 0;
            cleanQueue();
            LEDR = 0x200u;
            playback1 = millis() - 250u;
            gameState = STATE_PLAYBACK;
        }
        return;
    }

    if (gameState == STATE_GAMEOVER) {
        /* G2: LEDR3-0 flash three times non-blockingly */
        if (millis() - gameoverTimeMs >= 250u) {
            if ((LEDR & 0x0Fu) == 0x0Fu) gameoverTicks++;
            LEDR ^= 0x0Fu;
            gameoverTimeMs = millis();
            if (gameoverTicks >= 3) {
                LEDR = 0;
                gameState = STATE_IDLE;
                gameover = 1;
            }
        }
        return;
    }
}

int checkValue(uint16_t input)
{
    if (gameState != STATE_INPUT) return 0;

    if (queue_pop() == 0) return 0;

    if (input == queueOut) {
        score++;
        return 1;
    }

    triggerGameOver();
    return 0;
}

//-------------------------Task Definitions------------------------------//
static void playback_task(void)
{
    giveSequence();
}

unsigned int buttonVal = 0;
static void input_task(void)
{
    event_t ev;

    if (eventQueue_pop(&ev)) {
        /* Measure input latency: press ISR timestamp -> input_task sees it */
        uint32_t lat = hw_ticks() - ev.stamp;
        if (lat > in_lat_max) in_lat_max = lat;

        if (gameState != STATE_INPUT) return;

        buttonVal = ev.type;
        if (checkValue(buttonVal) == 0) return;

        /* G5: time from ready for this press to button edge */
        reactionTime = ev.stamp - readStart;
        if (reactionTime > maxReact) maxReact = reactionTime;
        sumReact += reactionTime;
        totalPresses++;
        reads++;

        /* Ready for next press immediately */
        readStart = ev.stamp;
        readStartMs = millis();

        if (reads >= roundNum) {
            /* Completed round -> 1 s pause before next round */
            pauseStartMs = millis();
            gameState = STATE_PAUSE;
            LEDR = 0;
        }
    }
}

static void display_task(void)
{
    update_display();
}

static void load_task(void)
{
    volatile unsigned int x = 0;
    unsigned int i, n; /* volatile, or the loop is optimized away */
    load_units = (SW & 0x200u) ? (SW & 0xFu) : 0u; /* SW9 on? then read SW3-0 */

    for (n = 0; n < load_units; n++)
        for (i = 0; i < LOAD_UNIT_ITERS; i++) x += i;
}

static void report_task(void)
{
    unsigned int i;
    logState(); // G6 game line
    nb_kv("V3-sched load=", load_units);
    nb_kv(" in_lat_max=", in_lat_max);
    nb_kv(" pb_err_max=", pb_err_max);
    nb_kv(" q_hwm=", q_hwm);
    nb_putc('\n');
    for (i = 0; i < 5u; i++) {
        nb_puts(tasks[i].name);
        nb_kv(": C=", tasks[i].c_max);
        nb_kv(" miss=", tasks[i].misses);
        nb_kv(" late=", tasks[i].lateness_max);
        nb_puts(" | ");
    }
    nb_putc('\n');
}

int main(void)
{
    initialize();

start:
    gameState = STATE_IDLE;
    while (checkGameStart() == 0) {
        tick_service();
        uart_drain();
    }

    uint32_t loopTime = millis();
    longestLoop = 0;
    for (int i = 0; i < 5; i++) tasks[i].next_release = ms_ticks;

    while (1) {
        tick_service();
        uart_drain();

        int k = sched_pick(ms_ticks);
        if (k >= 0) sched_run_one(k);

        uint32_t now_ms = millis();
        if (longestLoop < (now_ms - loopTime)) longestLoop = (now_ms - loopTime);
        loopTime = now_ms;

        if (gameover == 1) goto start;
    }
}
