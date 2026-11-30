/*
 * Copyright (c) godot-rust; Bromeon and contributors.
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 */

// Patched for Footloose Moose's Rapier fork: see the note at the top of blocking_cell.rs.

use std::mem::ManuallyDrop;
use std::ops::{Deref, DerefMut};
use std::sync::{Arc, Condvar, Mutex};
use std::thread::{self, ThreadId};

use crate::blocking_cell::ThreadTracker;
use crate::guards::{MutGuard, RefGuard};
use crate::panicking::InaccessibleGuard;

/// Extended version of [`panicking::RefGuard`](crate::panicking::RefGuard) that tracks which thread a reference belongs to and when it's dropped.
///
/// See [`panicking::RefGuard`](crate::panicking::RefGuard) for more details.
#[derive(Debug)]
pub struct RefGuardBlocking<'a, T> {
    inner: ManuallyDrop<RefGuard<'a, T>>,
    thread: ThreadId,
    changed: Arc<Condvar>,
    state: Arc<Mutex<ThreadTracker>>,
}

impl<'a, T> RefGuardBlocking<'a, T> {
    pub(crate) fn new(inner: RefGuard<'a, T>, changed: Arc<Condvar>, state: Arc<Mutex<ThreadTracker>>) -> Self {
        Self {
            inner: ManuallyDrop::new(inner),
            thread: thread::current().id(),
            changed,
            state,
        }
    }
}

impl<'a, T> Deref for RefGuardBlocking<'a, T> {
    type Target = <RefGuard<'a, T> as Deref>::Target;

    fn deref(&self) -> &Self::Target {
        self.inner.deref().deref()
    }
}

impl<T> Drop for RefGuardBlocking<'_, T> {
    fn drop(&mut self) {
        let mut state_lock = self.state.lock().unwrap();

        state_lock.remove_shared(self.thread);

        // SAFETY: guard is dropped exactly once, here, while state is guarded by `state_lock` preventing access from any other thread.
        unsafe { ManuallyDrop::drop(&mut self.inner) };

        self.changed.notify_all();
        drop(state_lock);
    }
}

/// Extended version of [`panicking::MutGuard`](crate::panicking::MutGuard) that tracks which thread a reference belongs to and when it's dropped.
///
/// See [`panicking::MutGuard`](crate::panicking::MutGuard) for more details.
#[derive(Debug)]
pub struct MutGuardBlocking<'a, T> {
    inner: ManuallyDrop<MutGuard<'a, T>>,
    changed: Arc<Condvar>,
    state: Arc<Mutex<ThreadTracker>>,
}

impl<'a, T> MutGuardBlocking<'a, T> {
    pub(crate) fn new(inner: MutGuard<'a, T>, changed: Arc<Condvar>, state: Arc<Mutex<ThreadTracker>>) -> Self {
        Self {
            inner: ManuallyDrop::new(inner),
            changed,
            state,
        }
    }
}

impl<'a, T> Deref for MutGuardBlocking<'a, T> {
    type Target = <MutGuard<'a, T> as Deref>::Target;

    fn deref(&self) -> &Self::Target {
        let _tracker_guard = self.state.lock().unwrap();
        self.inner.deref().deref()
    }
}

impl<T> DerefMut for MutGuardBlocking<'_, T> {
    fn deref_mut(&mut self) -> &mut Self::Target {
        let _tracker_guard = self.state.lock().unwrap();
        self.inner.deref_mut().deref_mut()
    }
}

impl<T> Drop for MutGuardBlocking<'_, T> {
    fn drop(&mut self) {
        let mut tracker = self.state.lock().unwrap();

        // SAFETY: guard is dropped exactly once, here, while state is guarded by `tracker` preventing access from any other thread.
        unsafe { ManuallyDrop::drop(&mut self.inner) };
        // Mutable borrows nest, and the inner guard's drop only succeeds for the newest one: this guard's.
        tracker.mut_owners.pop();

        self.changed.notify_all();
    }
}

/// Extended version of [`panicking::InaccessibleGuard`](crate::panicking::InaccessibleGuard) that blocks thread upon dropping.
///
/// While it lives, other threads may borrow the cell as a re-entrant borrow on this thread could. Dropping it waits until
/// those borrows have ended.
///
/// See [`panicking::InaccessibleGuard`](crate::panicking::InaccessibleGuard) for more details.
#[derive(Debug)]
pub struct InaccessibleGuardBlocking<'a, T> {
    inner: ManuallyDrop<InaccessibleGuard<'a, T>>,
    /// The number of mutable borrows when it was made: borrows past it were taken inside its window.
    level: usize,
    thread: ThreadId,
    changed: Arc<Condvar>,
    state: Arc<Mutex<ThreadTracker>>,
}

impl<'a, T> InaccessibleGuardBlocking<'a, T> {
    pub(crate) fn new(
        inner: InaccessibleGuard<'a, T>,
        level: usize,
        changed: Arc<Condvar>,
        state: Arc<Mutex<ThreadTracker>>,
    ) -> Self {
        Self {
            inner: ManuallyDrop::new(inner),
            level,
            thread: thread::current().id(),
            changed,
            state,
        }
    }

    /// Drop self if possible, otherwise returns self again.
    ///
    /// Used currently in the mock-tests, as we need a thread safe way to drop self. Using the normal drop
    /// logic may poison state, however it should not cause any UB either way.
    ///
    /// See [`panicking::InaccessibleGuard::try_drop`](crate::panicking::InaccessibleGuard::try_drop) for more details.
    pub fn try_drop(self) -> Result<(), Self> {
        let can_drop = {
            let _tracker_guard = self.state.lock();
            self.inner.can_drop()
        };

        if !can_drop { Err(self) } else { Ok(()) }
    }
}

impl<T> Drop for InaccessibleGuardBlocking<'_, T> {
    fn drop(&mut self) {
        let mut tracker = self.state.lock().unwrap();

        // Wait for borrows other threads took inside this window. A borrow of this thread's own still open here is a bug
        // in the caller, which the inner guard reports as before (waiting for it would never end).
        if !self.inner.can_drop() && tracker.others_above(self.thread, self.level) {
            tracker.closing.push(self.thread);
            while !self.inner.can_drop() && tracker.others_above(self.thread, self.level) {
                tracker = self.changed.wait(tracker).unwrap();
            }
            if let Some(index) = tracker.closing.iter().position(|id| *id == self.thread) {
                tracker.closing.swap_remove(index);
            }
        }

        // SAFETY: guard is dropped exactly once, here, while state is guarded by `tracker` preventing access from any other thread.
        unsafe { ManuallyDrop::drop(&mut self.inner) };

        self.changed.notify_all();
        drop(tracker)
    }
}
