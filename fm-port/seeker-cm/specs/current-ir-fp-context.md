# Current floating-point execution context

Recovery authority is executable2.61.0.69, SHA256
`fe6c093ce4133d98aaf93c89ce9f0643d3b57f862ecbe26bc5cb834725f821d6`.
These conclusions come from decoded instructions and thread/job call chains,
not from Unicorn's supplied1f80 MXCSR or assumptions about OS inheritance.

## Explicit setup

Startup1444e4b70 writes MXCSR at1444e4bc5..1444e4bdc:

`new = (old & 0xffff1fbf) | 0x8040`

The mask clears rounding-control bits13/14, DAZ bit6 and FTZ bit15; the OR
sets DAZ and FTZ. Thus it selects round-to-nearest with denormal operands and
underflow results flushed as specified by those SSE controls. It preserves
exception-mask and sticky-status bits. Do not describe its complete resulting
word as universally9fc0 or1f80; those other bits depend on the incoming state.

The same operation occurs in thread entry14411f660 at14411f743..14411f75a,
immediately before invoking the object's virtual0 at14411f76c. Thread creation
wrapper14411fa90 passes that entry at14411fb55. A separate queued-worker entry
143386040 performs the same operation at143386118..143386130 before queued
virtual+20 dispatch at1433861e8; creation1433857d0 supplies the entry at
14338580d. These are explicit per-worker setups, not inferred inheritance.

## Reached physics and countermeasure jobs

Thread-pool initializer143462b40 uses global148051188, installs worker vtable
146ce10a8 at143462edc, and calls14411fa90 at143462f0e. Its virtual0 is
143464220, which executes queued job virtual+8 at14346477c. Therefore its
jobs execute after the explicit FTZ/DAZ/nearest setup above.

CM collision jobs use this pool: dispatcher143463cc0 receives job vtable
146cb4b40/entry140324a70 from140388b33, and chunk jobs with vtable146cbee80/
entry140305eb0 from140324ba1. The chunk calls140318860 at140305efd. The
nonqueued fallback of143463cc0 calls job+8 directly at143463d84 and uses the
caller's current FP context.

The Rocket frame closure140308040 is passed by1402fa580 to ECS query
1433fe1a0. Its parallel arm calls1433f88f0 at1433fe724; that dispatcher submits
jobs through143463cc0 at1433f8c31 and1433f8d60, reaching the same normalized
pool. Its inline arm executes the closure in the caller's context. The exact
scheduling choice remains an explicit runtime input; it does not change the
recovered worker initialization rule.

## Algorithm dispatch and boundaries

The audited scalar libraries preserve separate SSE and AVX/FMA paths selected
by current dispatch state, including147b672f8. Their original instruction
order and constants are separate from thread MXCSR. The existing input
collections retain both dispatch variants. Some library routines temporarily
change FP control and restore it; that behavior is part of each recovered
routine, not permission to use a platform mathematical substitute.

The full register's inherited exception-mask/status bits and any caller-owned
temporary context are external runtime inputs. Their selection/update
mechanism is recovered; absent measurements are not a recovery blocker.
Actual port behavior under FTZ/DAZ, all inline call chains, browser arithmetic
and numerical acceptance remain separate implementation/validation work.
No new numerical or performance tests were run for this recovery audit.
