/*
 * Copyright (c) godot-rust; Bromeon and contributors.
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 */

//! The blocking cell across threads (the Footloose Moose patch: see src/blocking_cell.rs). Every wait that could hang is
//! bounded by a timeout, so a regression fails instead of hanging the test run.

use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::mpsc;
use std::sync::{Arc, Barrier};
use std::thread;
use std::time::Duration;

use godot_cell::blocking::GdCell;

/// A cell shared by threads, as godot-core shares one through its instance storage (the cell is Sync, not Send).
fn shared<T: Send>(value: T) -> &'static GdCell<T> {
    Box::leak(Box::new(GdCell::new(value)))
}

const PATIENCE: Duration = Duration::from_secs(5);

/// Runs `f` on a new thread and returns its result, failing the test if it doesn't finish within PATIENCE.
fn on_thread<R: Send + 'static>(f: impl FnOnce() -> R + Send + 'static) -> R {
    let (tx, rx) = mpsc::channel();
    thread::spawn(move || tx.send(f()).unwrap());
    rx.recv_timeout(PATIENCE).expect("the other thread is still blocked")
}

#[test]
fn another_thread_borrows_inside_a_window() {
    let cell = shared(1);
    let mut outer = cell.borrow_mut().unwrap();
    let outer_ref = &mut *outer;
    *outer_ref = 2;
    let window = cell.make_inaccessible(outer_ref).unwrap();

    // Before the patch this blocked until the window closed: a deadlock when this thread then waits for that one.
    let seen = {
                on_thread(move || {
            let mut inner = cell.borrow_mut().unwrap();
            let seen = *inner;
            *inner = 3;
            seen
        })
    };
    assert_eq!(seen, 2);

    let shared_seen = {
                on_thread(move || *cell.borrow().unwrap())
    };
    assert_eq!(shared_seen, 3);

    drop(window);
    assert_eq!(*outer, 3);
    drop(outer);
}

#[test]
fn closing_a_window_waits_for_the_other_thread() {
    let cell = shared(0);
    let order = Arc::new(AtomicUsize::new(0));
    let mut outer = cell.borrow_mut().unwrap();
    let window = cell.make_inaccessible(&mut *outer).unwrap();

    let holding = Arc::new(Barrier::new(2));
    let handle = {
        let (order, holding) = (order.clone(), holding.clone());
        thread::spawn(move || {
            let mut inner = cell.borrow_mut().unwrap();
            holding.wait();
            thread::sleep(Duration::from_millis(100));
            *inner = 7;
            order.store(1, Ordering::SeqCst);
        })
    };
    holding.wait();
    drop(window); // must wait for the other thread's borrow to end
    assert_eq!(order.load(Ordering::SeqCst), 1, "the window closed while the other thread still held its borrow");
    assert_eq!(*outer, 7);
    drop(outer);
    handle.join().unwrap();
}

#[test]
fn reentry_inside_a_window_waits_for_the_other_thread() {
    let cell = shared(0);
    let mut outer = cell.borrow_mut().unwrap();
    let window = cell.make_inaccessible(&mut *outer).unwrap();

    let holding = Arc::new(Barrier::new(2));
    let handle = {
        let holding = holding.clone();
        thread::spawn(move || {
            let mut inner = cell.borrow_mut().unwrap();
            holding.wait();
            thread::sleep(Duration::from_millis(100));
            *inner += 1;
        })
    };
    holding.wait();
    // This thread's re-entrant borrow (a callback calling back in) waits instead of failing.
    let mut again = cell.borrow_mut().unwrap();
    assert_eq!(*again, 1);
    *again += 1;
    drop(again);
    drop(window);
    assert_eq!(*outer, 2);
    drop(outer);
    handle.join().unwrap();
}

/// gdext #1707: a mutable borrow skipped waiting for another thread's shared borrow when this thread had claimed the cell
/// with an earlier shared borrow, and then failed.
#[test]
fn mutable_borrow_waits_for_other_threads_shared_borrow() {
    let cell = shared(0);
    let first = cell.borrow().unwrap();

    let holding = Arc::new(Barrier::new(2));
    let handle = {
        let holding = holding.clone();
        thread::spawn(move || {
            let shared = cell.borrow().unwrap();
            holding.wait();
            thread::sleep(Duration::from_millis(100));
            drop(shared);
        })
    };
    holding.wait();
    drop(first);
    let mut value = cell.borrow_mut().expect("a mutable borrow must wait for the other thread, not fail");
    *value = 1;
    drop(value);
    handle.join().unwrap();
}

#[test]
fn own_conflicts_still_fail() {
    let cell = GdCell::new(0);
    let mut held = cell.borrow_mut().unwrap();
    assert!(cell.borrow_mut().is_err(), "a second accessible &mut on one thread");
    assert!(cell.borrow().is_err(), "a & beside this thread's accessible &mut");
    *held = 1;
    drop(held);

    let shared = cell.borrow().unwrap();
    assert!(cell.borrow_mut().is_err(), "a &mut beside this thread's &");
    drop(shared);
}

#[test]
fn many_threads_with_windows_never_alias() {
    // T counts active accessible &mut borrows; it must never exceed one.
    struct Probe {
        active: AtomicUsize,
        total: usize,
    }
    let cell = shared(Probe { active: AtomicUsize::new(0), total: 0 });
    let threads: Vec<_> = (0..8)
        .map(|t| {
                        thread::spawn(move || {
                for i in 0..2000 {
                    let mut guard = cell.borrow_mut().unwrap();
                    assert_eq!(guard.active.fetch_add(1, Ordering::SeqCst), 0, "two accessible &mut at once");
                    guard.total += 1;
                    guard.active.fetch_sub(1, Ordering::SeqCst);
                    if (i + t) % 3 == 0 {
                        // A callback window, re-entering once on this thread.
                        let window = cell.make_inaccessible(&mut *guard).unwrap();
                        {
                            let mut again = cell.borrow_mut().unwrap();
                            assert_eq!(again.active.fetch_add(1, Ordering::SeqCst), 0, "two accessible &mut at once");
                            again.total += 1;
                            again.active.fetch_sub(1, Ordering::SeqCst);
                        }
                        drop(window);
                    }
                    if i % 5 == 0 {
                        drop(guard);
                        let shared = cell.borrow().unwrap();
                        assert_eq!(shared.active.load(Ordering::SeqCst), 0, "a & beside an accessible &mut");
                    }
                }
            })
        })
        .collect();
    let (tx, rx) = mpsc::channel();
    thread::spawn(move || {
        for handle in threads {
            handle.join().unwrap();
        }
        tx.send(()).unwrap();
    });
    rx.recv_timeout(Duration::from_secs(60)).expect("threads deadlocked");
    let expected: usize = (0..8).map(|t| 2000 + (0..2000).filter(|i| (i + t) % 3 == 0).count()).sum();
    assert_eq!(cell.borrow().unwrap().total, expected);
}

/// A thread already waiting when a window opens is woken (a lost wakeup left it asleep for the whole window: a deadlock
/// when the window's owner waits for it). Found by review.
#[test]
fn a_waiting_thread_wakes_when_a_window_opens() {
    let cell = shared(1);
    let mut outer = cell.borrow_mut().unwrap();
    let (tx, rx) = mpsc::channel();
    thread::spawn(move || {
        let mut inner = cell.borrow_mut().unwrap();
        *inner = 5;
        drop(inner);
        tx.send(()).unwrap();
    });
    thread::sleep(Duration::from_millis(200)); // the other thread is asleep on the condvar now
    let window = cell.make_inaccessible(&mut *outer).unwrap();
    rx.recv_timeout(PATIENCE).expect("the waiting thread never entered the open window");
    drop(window);
    assert_eq!(*outer, 5);
    drop(outer);
}

/// A window's owner closing it isn't kept out by another thread's stream of short borrows.
#[test]
fn closing_a_window_is_not_starved() {
    let cell = shared(0u64);
    let stop = Arc::new(AtomicUsize::new(0));
    let busy = {
        let stop = stop.clone();
        thread::spawn(move || {
            while stop.load(Ordering::SeqCst) == 0 {
                let mut value = cell.borrow_mut().unwrap();
                *value += 1;
            }
        })
    };
    for _ in 0..50 {
        let mut outer = cell.borrow_mut().unwrap();
        let window = cell.make_inaccessible(&mut *outer).unwrap();
        thread::sleep(Duration::from_millis(1));
        let begin = std::time::Instant::now();
        drop(window);
        assert!(begin.elapsed() < Duration::from_millis(500), "closing the window waited {:?}", begin.elapsed());
        drop(outer);
    }
    stop.store(1, Ordering::SeqCst);
    busy.join().unwrap();
}
