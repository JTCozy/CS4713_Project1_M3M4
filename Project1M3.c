#include <stdio.h>
#include <stdint.h>
	
#define LEDR        (*(volatile uint32_t *)0xFF200000)	// LEDs
#define HEXDISP     (*(volatile uint32_t *)0xFF200020)	// hex display
#define UART_DATA   (*(volatile uint32_t *)0xFF201000)	// uart data address
#define UART_CTRL   (*(volatile uint32_t *)0xFF201004) // uart control address
	
#define KEY_DATA    (*(volatile uint32_t *)0xFF200050) // push buttons
#define KEY_MASK    (*(volatile uint32_t *)0xFF200058)	
#define KEY_EDGE    (*(volatile uint32_t *)0xFF20005C) // push-button edge capture
#define SW    		(*(volatile uint32_t *)0xFF200000) // switches
	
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

static void uart_send_kv(const char *s, uint32_t v){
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
static volatile unsigned int queueSize = 0;
static volatile unsigned int q_hwm = 0;

static void eventQueue_push(unsigned int type, unsigned int stamp)
{
    unsigned int next = (eventHead + 1) % EVENTQSIZE;
    if (next == eventTail) { 
        eventDrops++; 
        return; 
    }
	
	queueSize++;
	if(queueSize > q_hwm) q_hwm = queueSize;
	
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
	
	queueSize--;
		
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
//-------------------------Task structure------------------------------//
typedef struct {
	const char *name;
	void (*run)(void); /* the function */
	
	unsigned int period; /* ms; 0 = event-driven (ready when a press is queued) */
	unsigned int prio; /* task priority */
	unsigned int next_release; /* ms: when it should run next */
	
	unsigned int misses; /* finished after its next release */
	unsigned int runs;
	unsigned int c_max; /* worst execution time seen, timer counts */
	unsigned int lateness_max; /* how late it started after its release, ms */
} task_t;

//instatiate tasks
static void playback_task(void);
static void input_task(void);
static void display_task(void);
static void report_task(void);

#define LOAD_UNIT_ITERS 20000u /* one unit; its length is measured, not chosen */
static unsigned int load_units = 0;
static void load_task(void);


//name, function, period, priority, next release, misses, runds, c_max, lateness_max
static task_t tasks[5] = { 
{ "playback", playback_task, 10u, 5, 0,0,0,0,0 },
{ "input", input_task, 0u, 4, 0,0,0,0,0 },
{ "load", load_task, 100u, 3, 0,0,0,0,0 },
{ "display", display_task, 250u, 2, 0,0,0,0,0 },
{ "report", report_task, 500u, 1, 0,0,0,0,0 },
};

//--------------------------------schedular----------------------//

static uint32_t hal_now(void) { return ms_ticks; }

static int task_ready(const task_t *t, unsigned int now_ms)
{
	if (t->period == 0u) return eventTail != eventHead; /* input: a press is queued */
	return (int)(now_ms - t->next_release) >= 0; /* subtract, then look at the sign */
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
	unsigned int start_ms = ms_ticks, t0 = hal_now(), c, end_ms;
	if (t->period) 
	{ 
		unsigned int late = start_ms - t->next_release;
		if (late > t->lateness_max) t->lateness_max = late; 
	}
	
	t->run(); t->runs++; /* run to completion */
	c = hal_now() - t0; if (c > t->c_max) t->c_max = c; /* Step 4: measure C */
	end_ms = ms_ticks;
	
	if (t->period) 
	{
		t->next_release += t->period;
		if ((int)(end_ms - t->next_release) >= 0) { /* finished after the next release */
			t->misses++; /* Step 8: count the miss ... */
			t->next_release = end_ms + t->period; /* ... and re-anchor from now */
		}
	}
}

//---------------------------State Functions-------------------------//

uint32_t playback1 = 0, playback2 = 0;
int gameover = 0;
unsigned int readStart = 0;
uint16_t currRound = 1;

static int checkGameStart(void){
    event_t ev;
 
    if((KEY_EDGE & 0xF) >= 1 || eventQueue_pop(&ev)){
        LFSRSeed = millis() * 128;
        KEY_EDGE = KEY_EDGE & 0xF;
        LEDR = 1u << 9;

        roundNum = 1;
		currRound = 1;
        score = 0;
		gameover = 0;
		
		while(eventQueue_pop(&ev));//clean queue
		cleanQueue();
		
        playback1 = millis();
        playback2 = millis();
        return 1;
    }
	
	
	
    return 0;
}


static void giveSequence(void){
	
	LEDR = 0x100 + (LEDR & 0X0FF);
    if(currRound <= roundNum)
    {
		//LEDR = LEDR << 1;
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
		return;
    }
	
    LEDR = 0x200 + (LEDR & 0X0FF);
	readStart = ms_ticks;
    return;
}

static int gameOverState();
uint16_t current = 0;
int checkValue(uint16_t input){
	
	if(millis() - readStart >= 3000){ 
       LEDR = 0;
    
       if(score > 0) meanReact = meanReact / score;
       gameOverState();
	   return 0;
    }
	
    current = queue_pop();
	
    if(current == 0) return 1;
    if(current == 1 && input == queueOut){
        score++;
        return 1;
    }
	
    gameOverState();
	
	LEDR = 0;
    return 0;    
}

static int gameOverState(){
	int gameoverTicks = 0;
	int gameoverTime = millis();
	
	logGameover();
	while(gameoverTicks < 3){
	
    	if(millis() - gameoverTime >= 250){
        	if((LEDR & 0xF) == 0xF) gameoverTicks++;
        	LEDR ^= 0xF;
        	gameoverTime = millis();
   		}
		tick_service();
	}
	
	gameover = 1;
    return 1;
}
//-------------------------Task structure------------------------------//
static void playback_task(void) { 
	giveSequence();	
}

unsigned int buttonVal = 0;
int reads = 0;
static void input_task(void)
{
	event_t ev;
	
    if(eventQueue_pop(&ev)){
		buttonVal = ev.type;
	
		if(checkValue(buttonVal) == 0) return;
	
    	reactionTime = ev.stamp - readStart;
                    
    	if(reactionTime > maxReact) maxReact = reactionTime;
    	meanReact += reactionTime;
		reads++;
	}
	
	if(reads >= roundNum){
		roundNum++; currRound = 1;
		playback1 = millis();                         
        playback2 = millis();
		reads = 0;
		return;
	}
	
	//tick_service();
	//readStart = millis();
	return;
}

static void display_task(void) { 
	update_display();
}

static void load_task(void)
{
	volatile unsigned int x = 0; unsigned int i, n; /* volatile, or the loop is optimized away */
	load_units = (SW & 0x200u) ? (SW & 0xFu) : 0u; /* SW9 on? then read SW3-0 */
	
	for (n = 0; n < load_units; n++)
	for (i = 0; i < LOAD_UNIT_ITERS; i++) x += i;
}

static void report_task(void)
{
	unsigned int i;
	logState("V3"); //the game line, as in V1/V2 
	uart_send_kv("V3-sched load=", load_units);
	//uart_send_kv("in_lat_max=", in_lat_max);
	//uart_send_kv("tick_err_max_ms=", tick_err_max);
	uart_send_kv("\nq_hwm=", q_hwm);
	for (i = 0; i < 5u; i++) {
		putc_(' '); puts_(tasks[i].name);
		uart_send_kv(": C=", tasks[i].c_max);
		uart_send_kv(" miss=", tasks[i].misses); uart_send_kv(" late=", tasks[i].lateness_max);
	}
	putc_('\n');
}

int main(void)
{
    initialize();

start:
	while(checkGameStart() == 0) tick_service(); //wait for input
	
	uint32_t loopTime = 0; 
	for (int i = 0; i < 5; i++) tasks[i].next_release = ms_ticks;
    while(1){
		tick_service();
		
		int k = sched_pick(ms_ticks);
		if (k >= 0) sched_run_one(k);
		//else uart_task();
		
		if(longestLoop < millis() - loopTime) longestLoop = (millis() - loopTime);
        loopTime = millis();
		
		if(gameover == 1) goto start;
    }
}