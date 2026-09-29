# lab1-solution — reference implementation (B-L475E-IOT01A)

Two bins, one per stage of `stm32/lab1/LESSON.md`:

```sh
cargo run --release --bin stage_a   # Ticker-driven, no hand-written ISR
cargo run --release --bin stage_b   # TIM2 hardware timer + #[interrupt] fn TIM2()
```

Read `src/bin/stage_a.rs` first; `stage_b.rs` changes only the timer path.
