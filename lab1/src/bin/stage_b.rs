#![no_std]
#![no_main]

//! Lab 1, Stage B — same behaviour as Stage A, but Task_2's 10 s period comes
//! from hardware timer TIM2 and a hand-written interrupt service routine,
//! matching the lab sheet literally.
//!
//! What changes versus Stage A:
//!   * TIMER_SEM is `CriticalSectionRawMutex`: an ISR writes it, so the
//!     task-side read must briefly mask interrupts. The compiler rejects the
//!     thread-mode variant in this position.
//!   * The timer handle lives in a blocking mutex + RefCell so the ISR can reach
//!     it without `static mut`. This is the "stretch goal" form; a `static mut`
//!     with a SAFETY comment is the minimal alternative.
//!   * The ISR does three things only: check/clear the flag, signal, return.

use core::cell::RefCell;

use defmt::info;
use embassy_executor::Spawner;
use embassy_stm32::exti::{self, ExtiInput};
use embassy_stm32::gpio::{Level, Output, Pull, Speed};
use embassy_stm32::interrupt::InterruptExt;
use embassy_stm32::peripherals::TIM2;
use embassy_stm32::timer::low_level::Timer;
use embassy_stm32::{bind_interrupts, interrupt};
use embassy_sync::blocking_mutex::raw::{CriticalSectionRawMutex, ThreadModeRawMutex};
use embassy_sync::blocking_mutex::Mutex as BlockingMutex;
use embassy_sync::mutex::Mutex;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Instant, Ticker};
use static_cell::StaticCell;
use {defmt_rtt as _, panic_probe as _};

bind_interrupts!(struct Irqs {
    EXTI15_10 => exti::InterruptHandler<interrupt::typelevel::EXTI15_10>;
});

type LedMutex = Mutex<ThreadModeRawMutex, Output<'static>>;
static LED: StaticCell<LedMutex> = StaticCell::new();

static BUTTON_SEM: Signal<ThreadModeRawMutex, ()> = Signal::new();
/// Written from the TIM2 ISR -> must be the critical-section flavour.
static TIMER_SEM: Signal<CriticalSectionRawMutex, ()> = Signal::new();

/// The TIM2 driver handle, shared between `main` (configures it) and the ISR
/// (clears its flag). `BlockingMutex` + `RefCell` is the ISR-safe shared cell:
/// `lock` runs a closure inside a critical section, no `await`, no `static mut`.
static TIM2_HANDLE: BlockingMutex<CriticalSectionRawMutex, RefCell<Option<Timer<'static, TIM2>>>> =
    BlockingMutex::new(RefCell::new(None));

/// The interrupt service routine. The hardware jumps here on every TIM2 update
/// event; the name must match the vector. No arguments, no return value, and
/// it must clear the flag or it re-enters forever.
#[interrupt]
#[allow(non_snake_case)]
fn TIM2() {
    TIM2_HANDLE.lock(|cell| {
        if let Some(tim) = cell.borrow().as_ref() {
            // Reads SR.UIF and clears it; false means a spurious entry.
            if tim.clear_update_interrupt() {
                TIMER_SEM.signal(()); // the "semaphore give from ISR"
            }
        }
    });
}

async fn blink(led: &LedMutex, who: &str, total: Duration, hz: u64) {
    let mut led = led.lock().await;
    info!("{}: acquired LED, blinking {} ms at {} Hz", who, total.as_millis(), hz);
    let deadline = Instant::now() + total;
    let mut half_period = Ticker::every(Duration::from_hz(2 * hz));
    while Instant::now() < deadline {
        led.toggle();
        half_period.next().await;
    }
    led.set_low();
    info!("{}: released LED", who);
}

#[embassy_executor::task]
async fn task_1(led: &'static LedMutex) {
    loop {
        BUTTON_SEM.wait().await;
        info!("task_1: took button semaphore");
        blink(led, "task_1", Duration::from_secs(5), 1).await;
    }
}

#[embassy_executor::task]
async fn task_2(led: &'static LedMutex) {
    loop {
        TIMER_SEM.wait().await;
        info!("task_2: took timer semaphore");
        blink(led, "task_2", Duration::from_secs(2), 10).await;
    }
}

/// Configure TIM2 for a 10 s update period and arm its interrupt.
///
/// `set_frequency` takes whole hertz and cannot express 0.1 Hz, so we program
/// the two dividers by hand: prescaler brings the timer clock down to 1 kHz,
/// auto-reload counts 10 000 of those ticks. TIM2 is a 32-bit timer, so far
/// larger periods would also fit.
fn start_tim2_10s(tim: Timer<'static, TIM2>) {
    let clock_hz = tim.get_clock_frequency().0;
    let regs = tim.regs_core();
    regs.psc().write_value(u16::try_from(clock_hz / 1_000 - 1).expect("timer clock / 1 kHz fits the 16-bit prescaler"));
    regs.arr().write(|w| w.set_arr(10_000 - 1));
    // Force an update event so PSC/ARR are loaded now, then discard the flag
    // that event raises, so the first real tick is 10 s from `start`.
    regs.egr().write(|w| w.set_ug(true));
    tim.clear_update_interrupt();
    tim.enable_update_interrupt(true);

    // Publish the handle before unmasking the vector: the ISR may fire on the
    // very next instruction after `enable`.
    TIM2_HANDLE.lock(|cell| *cell.borrow_mut() = Some(tim));
    unsafe { interrupt::TIM2.enable() };
    TIM2_HANDLE.lock(|cell| {
        if let Some(t) = cell.borrow().as_ref() {
            t.start();
        }
    });
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let p = embassy_stm32::init(Default::default());

    let led: &'static LedMutex = LED.init(Mutex::new(Output::new(p.PB14, Level::Low, Speed::Low)));
    let mut button = ExtiInput::new(p.PC13, p.EXTI13, Pull::Up, Irqs);

    // `Timer::new` enables and resets TIM2's clock in the RCC.
    start_tim2_10s(Timer::new(p.TIM2));

    spawner.spawn(task_1(led).expect("task_1 is spawned exactly once"));
    spawner.spawn(task_2(led).expect("task_2 is spawned exactly once"));
    info!("stage B running: TIM2 armed, press B1");

    loop {
        button.wait_for_falling_edge().await;
        info!("button: falling edge -> signal");
        BUTTON_SEM.signal(());
    }
}
