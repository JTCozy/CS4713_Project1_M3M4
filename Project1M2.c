#include <stdio.h>
#include <stdint.h>
	
#define LEDR        (*(volatile uint32_t *)0xFF200000)	// LEDs
#define HEXDISP     (*(volatile uint32_t *)0xFF200020)	// hex display
#define UART_DATA   (*(volatile uint32_t *)0xFF201000)	// uart data address
#define UART_CTRL   (*(volatile uint32_t *)0xFF201004) // uart control address
	
#define KEY_DATA    (*(volatile uint32_t *)0xFF200050) // push buttons
#define KEY_MASK    (*(volatile uint32_t *)0xFF200058)	
#define KEY_EDGE    (*(volatile uint32_t *)0xFF20005C) // push-button edge capture

#define TMR_STATUS  (*(volatile uint32_t *)0xFF202000)
#define TMR_CONTROL (*(volatile uint32_t *)0xFF202004)
#define TMR_PERIODL (*(volatile uint32_t *)0xFF202008)
#define TMR_PERIODH (*(volatile uint32_t *)0xFF20200C)
#define TMR_SNAPL   (*(volatile uint32_t *)0xFF202010)   /* counter snapshot */
#define TMR_SNAPH   (*(volatile uint32_t *)0xFF202014)

#define TICKS_PER_MS 100000u    /* interval timer counts at 100 MHz */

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

static void timer_init(void){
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

//--------------------------Hex Display Functions--------------------//
static const unsigned char SEG[10] = {
    0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F
};

static void show_hex(uint32_t v, uint32_t u)      /* HEX3..HEX0 */
{
    HEXDISP =  ((unsigned int)SEG[(v / 10) % 10] << 24)
             | ((unsigned int)SEG[ v      % 10] << 16) 
             | ((uint32_t)SEG[(u / 10)    % 10] <<  8)
             | ((uint32_t)SEG[ u          % 10]); 
}

uint16_t roundNum = 1;
uint16_t reactionTime = 0;
uint16_t tempTime = 0;
static void update_display(void)
{
    if(reactionTime > 99) tempTime = 99;
    else tempTime = reactionTime;
    show_hex(tempTime, roundNum % 100);
}

//---------------------------Event Queue Code---------------------//
#define EVENTQSIZE 16

typedef struct { 
    unsigned int type; 
    unsigned int stamp; 
} event_t;

static volatile event_t eventQueue[EVENTQSIZE];
static volatile unsigned int eventHead = 0;      /* written ONLY by ISR */
static volatile unsigned int eventTail = 0;      /* written ONLY by main */
static volatile unsigned int eventDrops = 0;

static void eventQueue_push(unsigned int type, unsigned int stamp)
{
    unsigned int next = (eventHead + 1) % EVENTQSIZE;
    if (next == eventTail) { 
        eventDrops++; 
        return; 
    }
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
    return 1;
}

static void cleanEventQueue(void)
{
    event_t dummy;
    while (eventQueue_pop(&dummy));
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

static int queueIsEmpty(void)
{
    if (q_head == q_tail) return 1;
    return 0;
}

static void cleanQueue(void)
{
    while(queue_pop() != 0);
}

//------------------- Button ISR (Rule G5 / V2) -------------------//
void key_isr(void)
{
    unsigned int pressed = KEY_EDGE & 0xF;
    unsigned int timestamp = millis();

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

//----------------------------Misc Functions------------------------//
uint32_t longestLoop = 0;
static void logState(const char* state){
    puts_("State: "); puts_(state); puts_("; Round: "); put_dec(roundNum); 
    puts_("; Latest Reaction: "); put_dec(reactionTime);
    puts_("; Longest Loop: "); put_dec(longestLoop);
    putc_('\n');
}

uint16_t maxReact = 0, meanReact = 0, score = 0;
static void logGameover(void){
    puts_("Score: "); put_dec(score); puts_("; Mean Reaction: "); put_dec(meanReact); 
    puts_("; Worst Reaction: "); put_dec(maxReact);
    putc_('\n');
}

static void initialize(void){
    KEY_EDGE = KEY_EDGE & 0xF; 
    KEY_MASK = 0xF;              // Enable interrupts for keys 3-0
    LEDR = 0;
    timer_init();
    set_A9_IRQ_stack();
    config_GIC();
    enable_A9_interrupts();
}

//---------------------------State Functions-------------------------//
typedef enum {IDLE = 0, PLAYBACK = 1, READING = 2, CHECKING = 3, PAUSE = 4, GAMEOVER = 5} state_t;
static const char* stateSTR[6] = {
    "IDLE", "PLAYBACK", "READING", "CHECKING", "PAUSE", "GAMEOVER"
};

uint32_t playback1 = 0, playback2 = 0;
state_t checkGameStart(void){
    event_t ev;
   
    if((KEY_EDGE & 0xF) >= 1 || eventQueue_pop(&ev)){
        LFSRSeed = millis() * 128;
        KEY_EDGE = KEY_EDGE & 0xF;
        LEDR = 1u << 9;
        playback1 = millis();
        playback2 = millis();
        roundNum = 1;
        score = 0;
        return PLAYBACK;
    }
    return IDLE;
}

uint16_t currRound = 1;

state_t giveSequence(void){
    if(currRound <= roundNum)
    {
        if(millis() - playback1 >= 500){
            LFSRSeed = lfsr_fib(LFSRSeed);
            LEDR += 1u << ((unsigned int)(LFSRSeed >> 12) % 4); 
            playback1 = millis();                         
            playback2 = millis();
        }else if(millis() - playback2 >= 250 && ((LEDR & 0xF) >= 1)){
            queue_push(LEDR & 0xF); 
            LEDR ^= LEDR & 0xF; 
            playback1 = millis();
            playback2 = millis();
            currRound++;
        }
    } else {
        LEDR = LEDR >> 1; 
        return READING; 
    }
    return PLAYBACK;
}

uint16_t current = 0;
state_t checkValue(uint16_t input){
    current = queue_pop();
    if(current == 0) return PAUSE;
    if(current == 1 && input == queueOut){
        score++;
        return READING;
    }
	
	LEDR = 0;
    logGameover();
    return GAMEOVER;    
}

int main(void)
{
    initialize();
    static state_t state = IDLE; 
        
    uint32_t updateTime = 0, readStart = 0, pauseTime = 0, loopTime = 0; 
    uint16_t gameoverTicks = 0; uint32_t gameoverTime = 0;
    uint32_t buttonVal = 0;
    event_t ev;
    
    while(1){
        tick_service();
        
        switch (state) {
            case IDLE:
                LEDR = (LEDR & 0X300) + (KEY_DATA & 0xF);
                state = checkGameStart();
                currRound = 1;
                break;
                
            case PLAYBACK:
                state = giveSequence();
                if(state == READING){
                    cleanEventQueue(); // clear any presses during playback
                    readStart = millis();
                }
                break;
                
            case READING:
                LEDR = (LEDR & 0X300) + (KEY_DATA & 0xF);
                
                // Drain event queue populated by ISR
                if(eventQueue_pop(&ev)){
                    buttonVal = ev.type;
                    reactionTime = ev.stamp - readStart;
                    
                    if(reactionTime > maxReact) maxReact = reactionTime;
                    meanReact += reactionTime;
                    
                    state = CHECKING;
                }
                
                if(queueIsEmpty()){
					state = PAUSE;
					LEDR = 0; 
					pauseTime = millis();
				}
				
                if(millis() - readStart >= 3000){ 
                    state = GAMEOVER;
                    LEDR = 0;
					
                    cleanQueue();
                    cleanEventQueue();
					
                    if(score > 0) meanReact = meanReact / score;
                    logGameover();
                }
                break;
                
            case CHECKING:
                state = checkValue(buttonVal);
                readStart = millis();
                if(state == PAUSE){ 
                    LEDR = 0; 
                    pauseTime = millis();
                }
                break;
                
            case PAUSE:
                if(millis() - pauseTime >= 1000){ 
                    state = PLAYBACK;
                    roundNum++; 
                    LEDR = 1u << 9; 
                    currRound = 1;
                }
                break;
                
            case GAMEOVER:
                if(gameoverTicks >= 3){
                    state = IDLE;
                    gameoverTicks = 0;
					
					// Drain any stale events from queue before moving back to Idle
    				while(eventQueue_pop(&ev));
					cleanQueue();
					KEY_EDGE = KEY_EDGE & 0xF;
                    break;
                }
                if(millis() - gameoverTime >= 250){
                    if((LEDR & 0xF) == 0xF) gameoverTicks++;
                    LEDR ^= 0xF;
                    gameoverTime = millis();
                }
                break;
                
            default:
                break;
        }
        
        update_display();
        if(millis() - updateTime >= 500){   
            logState(stateSTR[state]);
            updateTime = millis();
        }
        
		if(longestLoop < millis() - loopTime) longestLoop = (millis() - loopTime);
        loopTime = millis();
    }
}