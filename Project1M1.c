#include <stdio.h>
#include <stdint.h>
	
#define LEDR        (*(volatile uint32_t *)0xFF200000)	//LEDs
#define HEXDISP     (*(volatile uint32_t *)0xFF200020)	//hex display
#define UART_DATA   (*(volatile uint32_t *)0xFF201000)		//uart data address
#define UART_CTRL   (*(volatile uint32_t *)0xFF201004) //uart control address
	
#define KEY_DATA    (*(volatile uint32_t *)0xFF200050) //push buttons
#define KEY_MASK    (*(volatile uint32_t *)0xFF200058) 
#define KEY_EDGE    (*(volatile uint32_t *)0xFF20005C) //unused in polling

#define TMR_STATUS  (*(volatile uint32_t *)0xFF202000)
#define TMR_CONTROL (*(volatile uint32_t *)0xFF202004)
#define TMR_PERIODL (*(volatile uint32_t *)0xFF202008)
#define TMR_PERIODH (*(volatile uint32_t *)0xFF20200C)
#define TMR_SNAPL   (*(volatile uint32_t *)0xFF202010)   /* counter snapshot */
#define TMR_SNAPH   (*(volatile uint32_t *)0xFF202014)

#define TICKS_PER_MS 100000u    /* the interval timer counts at 100 MHz here */
 
/* ---- GIC: CPU interface (GICC) and distributor (GICD) ---- 
		addressing for ARM Generic Interrupt Controller	unused in polling*/
#define GICC_CTLR   (*(volatile uint32_t *)0xFFFEC100)   /* CPU interface on  */
#define GICC_PMR    (*(volatile uint32_t *)0xFFFEC104)   /* priority mask     */
#define GICC_IAR    (*(volatile uint32_t *)0xFFFEC10C)   /* interrupt type    */
#define GICC_EOIR   (*(volatile uint32_t *)0xFFFEC110)   /* done with it      */
#define GICD_CTLR   (*(volatile uint32_t *)0xFFFED000)   /* distributor on    */
#define GICD_ISENABLER ((volatile uint32_t *)0xFFFED100) /* set-enable array  */
#define GICD_ICENABLER ((volatile uint32_t *)0xFFFED180) /* clear-enable array*/
#define GICD_ITARGETSR ((volatile uint8_t  *)0xFFFED800) /* one byte per IRQ  */

	
//-----------------------Timer Functions-----------------------------//
static volatile uint32_t ms_ticks = 0;

static uint32_t tick_last_hw = 0;   /* hw_ticks() at the last service   */
static uint32_t tick_carry   = 0;   /* counts left over, under 1 ms     */

/* Counter function */
static uint32_t hw_ticks(void)
{
    uint32_t lo, hi;

    TMR_SNAPL = 0;                      /* any write takes an atomic snapshot */
    lo = TMR_SNAPL & 0xFFFFu;
    hi = TMR_SNAPH & 0xFFFFu;
    return ~((hi << 16) | lo);
}

/* initialize the time */
static void timer_init(void){
    TMR_CONTROL = 0x8;                  /* STOP before reprogramming         */
    TMR_PERIODL = 0xFFFFu;              /* the longest period: free-running  */
    TMR_PERIODH = 0xFFFFu;
    TMR_STATUS  = 0x1;                  /* clear a stale TO flag             */
    TMR_CONTROL = 0x6;                  /* CONT | START, ITO off             */

    tick_last_hw = hw_ticks();
    tick_carry   = 0;
}

static uint32_t millis(void) { return ms_ticks; }

/* updates the time elapsed */
static void tick_service(void)
{
    uint32_t now   = hw_ticks();
    uint32_t delta = (now - tick_last_hw) + tick_carry;
    tick_last_hw = now;
    ms_ticks    += delta / TICKS_PER_MS;
    tick_carry   = delta % TICKS_PER_MS;
}

/*testing purposes
static void delay_ms(unsigned int ms)
{
    unsigned int start = ms_ticks;
    while (ms_ticks - start < ms)
        tick_service();       
}
//----------------------------End of Timer-----------------------------*/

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

//--------------------------End of UART-----------------------------*/

//--------------------------Hex Display Functions--------------------//
static const unsigned char SEG[10] = {
    0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F
};

static void show_hex(uint32_t v, uint32_t u)      /* four decimal digits on HEX3..HEX0 */
{
    /* Each digit sits in its own BYTE: HEX0 = bits 6:0, HEX1 = 14:8,
     * HEX2 = 22:16, HEX3 = 30:24. fields are byte-aligned */
    HEXDISP =  ((unsigned int)SEG[(v / 10) % 10] << 24)
          	 | ((unsigned int)SEG[ v       % 10] << 16) 
			 | ((uint32_t)SEG[(u / 10)     % 10] <<  8)
          	 | ((uint32_t)SEG[ u           % 10]); 
}

uint16_t roundNum = 1;
uint16_t reactionTime = 0;
uint16_t tempTime = 0;
static void update_display(void)
{
	if(reactionTime > 99){
		tempTime = 99;
	}else{
		tempTime = reactionTime;
	}
    show_hex(tempTime, roundNum % 100);
}
//------------------------End of Hex Display----------------------------*/

//------------------------Non Event Circular Queue Code---------------------------//
#define QSIZE 99 //maximum rounds

static volatile uint16_t queue[QSIZE];
static volatile uint32_t head = 0;       
static volatile uint32_t tail = 0;       
static volatile uint32_t dropped = 0;
//static volatile uint32_t queued = 0;

static void queue_push(uint16_t button)
{
    uint32_t next = (head + 1) % QSIZE;

	queue[head] = button;
    if (next == tail) { printf("dropped events: %ld", dropped++); return; }
    head = next;
	//queued++;

}

uint16_t queueOut = 0;
static int queue_pop()
{
	queueOut = queue[tail];
	
    if (head == tail) return 0;
    tail = (tail + 1) % QSIZE;
	
	//queued--;
    return 1;
}

static int queueIsEmpty(){
	if (head == tail) return 1;
	return 0;
}

static void cleanQueue(){
	while(queue_pop() != 0); //pop all values
	return;
}
//------------------------End of Queue---------------------------------*/


//------------------------LFSR(Fibonnaci)------------------------------//
uint16_t LFSRSeed = 0;

uint16_t lfsr_fib(uint16_t seed)
{
    uint16_t lfsr = seed;
    uint16_t bit;                    

    bit = ((lfsr >> 0) ^ (lfsr >> 2) ^ (lfsr >> 3) ^ (lfsr >> 5)) & 1u; //determine next bit
    lfsr = (lfsr >> 1) | (bit << 15); //shift bits
    
    return lfsr;
}
//---------------------------End of LFSR-------------------------------*/

/*
static void logButtonPressToQueue(uint16_t original, uint16_t input){
	puts_("Comparing Input: "); put_dec(input); puts_(" to Value: "); put_dec(original); 
	putc_('\n');
}
static void logValue(uint16_t input){
	puts_("Checking Input: "); put_dec(input);
	putc_('\n');
}
//------------Debug----------*/

//----------------------------Misc Functions------------------------//
uint32_t longestLoop = 0;
static void logState(const char* state){
	puts_("State: "); puts_(state); puts_("; Round: "); put_dec(roundNum); 
	puts_("; Latest Reaction: "); put_dec(reactionTime);
	puts_("; Longest Loop: "); put_dec(longestLoop);
	putc_('\n');
}

uint16_t maxReact = 0, meanReact = 0, score = 0;
static void logGameover(){
	puts_("Score: "); put_dec(score); puts_("; Mean Reaction: "); put_dec(meanReact); 
	puts_("; Worst Reaction: "); put_dec(maxReact);
	putc_('\n');
}

static void initialize(){
	KEY_EDGE = KEY_EDGE & 0xF; //clear components
	LEDR = 0;
	
    timer_init();
}


//----------------------------End of Misc --------------------------*/

//---------------------------State Functions-------------------------//
typedef enum {IDLE = 0 , PLAYBACK = 1, READING = 2, CHECKING = 3, PAUSE = 4, GAMEOVER = 5} state_t; //states of the state machine
static const char* stateSTR[6] = {
    "IDLE", "PLAYBACK", "READING", "CHECKING", "PAUSE", "GAMEOVER"
};

uint32_t playback1 = 0, playback2 = 0;
state_t checkGameStart(){
	if((KEY_EDGE & 0xF) >= 1){
		LFSRSeed = millis() * 128;
					
		KEY_EDGE = KEY_EDGE & 0xF;
		LEDR = 1u << 9;
		
		playback1 = millis();
		playback2 = millis();
		
		roundNum = 1;
		return PLAYBACK;
	}
	return IDLE;
}

uint16_t currRound = 1;

state_t giveSequence(){
	if(currRound <= roundNum)
	{
		if(millis() - playback1 >= 500){ //only execute every 500 ms
			LFSRSeed = lfsr_fib(LFSRSeed);
			LEDR += 1u << ((unsigned int)(LFSRSeed >> 12) % 4); //take last 4 bits of lfsr then set to value range: 0-3
			
			playback1 = millis(); 						  //mutually exclusive, so update both
			playback2 = millis();
		}else if(millis() - playback2 >= 250 && ((LEDR & 0xF) >= 1)){
			queue_push(LEDR & 0xF); //put LED value in queue
			LEDR ^= LEDR & 0xF; //flip led off
			
			playback1 = millis();
			playback2 = millis();
			currRound++;
		}
		
	} else {
		LEDR = LEDR >> 1; //swap to LED 8 for player turn
		return READING; //playback done, return to reading state
		
	}
	return PLAYBACK;
}

uint16_t current = 0;
state_t checkValue(uint16_t input){
	current = queue_pop();
	
	//logButtonPressToQueue(queueOut, input);
	
	if(current == 0) return PAUSE;
	if(current == 1 && input == queueOut){
		score++;
		return READING;
	}
	
	LEDR = (LEDR & 0X300);
	logGameover();
	return GAMEOVER;	
}
//------------------------------End of State------------------------*/


int main(void)
{
	initialize();
	static state_t state = IDLE; //intialize to idle state
	
		
	uint32_t updateTime = 0, readStart = 0, pauseTime = 0, loopTime = 0; 
	uint16_t gameoverTicks = 0; uint32_t gameoverTime = 0;
	uint32_t buttonVal = 0;
	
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
					KEY_EDGE = KEY_EDGE & 0xF; //reset edges before leaving
					readStart = millis();
				}
				break;
				
			case READING:
				LEDR = (LEDR & 0X300) + (KEY_DATA & 0xF);
				
				if((KEY_EDGE & 0xF) >= 1){ //if any key press
					buttonVal = (KEY_EDGE & 0xF); //save value
					reactionTime = millis() - readStart;
					
					if(reactionTime > maxReact) maxReact = reactionTime; //get max reaction
					meanReact += reactionTime; //add to mean reaction for later averaging
					
					KEY_EDGE = KEY_EDGE & 0xF; //clear edges
					state = CHECKING;
				}
				
				if(queueIsEmpty()){
					state = PAUSE;
					LEDR = 0; 
					pauseTime = millis();
				}
				
				if(millis() - readStart >= 3000){ //three seconds = gameover
					state = GAMEOVER;
					LEDR = 0;
					
					cleanQueue();
					if(score != 0) meanReact = meanReact / score; //calculate mean
					logGameover();
				}
				
				break;
				
			case CHECKING:
				state = checkValue(buttonVal);
				
				readStart = millis();
				
				if(state == PAUSE){ //correct sequence, so pause
					LEDR = 0; 
					pauseTime = millis();
				}
				
				break;
				
			case PAUSE:
				if(millis() - pauseTime >= 1000){ //one second wait
					state = PLAYBACK;
					
					roundNum++; //higher round
					LEDR = 1u << 9; //go back to playback with refresh values
					currRound = 1;
				}
				break;
				
			case GAMEOVER:
				if(gameoverTicks >= 3){
					state = IDLE;
					gameoverTicks = 0;
					break;
				}
		
				if(millis() - gameoverTime >= 250){
					if((LEDR & 0xF) == 0xF) gameoverTicks++; //only iterate every other run using leds
					LEDR ^= 0xF;
					
					gameoverTime = millis();
				}
				break;
				
			default:
				break;
		}
		
		update_display();
		if(millis() - updateTime >= 500){ //log to JTAG UART
			logState(stateSTR[state]);
			updateTime = millis();
		}
		
		
		
		if(longestLoop < millis() - loopTime) longestLoop = (millis() - loopTime);
		loopTime = millis();
		
	}
}
