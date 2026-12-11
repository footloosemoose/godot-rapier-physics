/*
 * Copyright (c) godot-rust; Bromeon and contributors.
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 */

// Patched for Footloose Moose's Rapier fork (vendor/godot-cell, from godot-cell 0.5.5; carried to 0.5.6 unchanged: 0.5.6 changed
// only this file's ThreadTracker storage, which the tracker below replaces). Two changes to the blocking cell:
//
// 1. A thread that has made its mutable borrow inaccessible (`base_mut()`, e.g. while a Godot callback runs) no longer
//    keeps other threads out: while no accessible mutable borrow exists, any thread may borrow, with the same rules a
//    re-entrant borrow on the owning thread follows. Dropping the inaccessible guard waits until borrows that other threads
//    took in the meantime have ended. Before, other threads waited for the whole window, so a main thread that waited on
//    such a thread from inside a callback deadlocked.
// 2. Each borrow records which thread holds it, so a mutable borrow waits for other threads' shared borrows (gdext issue
//    #1707: the old tracker could skip waiting and fail).
//
// 3. A window being closed gets priority over new borrows from threads holding none, so a stream of short borrows can't
//    starve its owner. Like stock godot-cell, the cell can still deadlock when threads wait on each other outside it (A closes
//    its window, waiting for B's borrow; B waits for C; C, holding nothing, waits for A's window). Rapier's only window is
//    flush_queries on the main thread, and other threads' calls never wait on a third thread while holding a borrow.
//
// Every change to the inner cell's state happens under `tracker`, so the inner (single-threaded) cell only ever sees one
// thread at a time, and it enforces what it always did: at most one accessible `&mut T`, and no `&T` beside it.

use std::error::Error;
use std::pin::Pin;
use std::sync::{Arc, Condvar, Mutex};
use std::thread::{self, ThreadId};

use crate::blocking_guards::{InaccessibleGuardBlocking, MutGuardBlocking, RefGuardBlocking};
use crate::cell::GdCellInner;

/// Blocking version of [`panicking::GdCell`](crate::panicking::GdCell) for multithreaded usage.
///
/// This version of GdCell blocks the current thread if it does not yet hold references to the cell and another thread holds
/// a conflicting accessible one.
///
/// See [`panicking::GdCell`](crate::panicking::GdCell) for more details on the base GdCell implementation.
pub struct GdCellBlocking<T> {
    inner: Pin<Box<GdCellInner<T>>>,
    tracker: Arc<Mutex<ThreadTracker>>,
    /// Notified whenever a borrow or an inaccessible window ends.
    changed: Arc<Condvar>,
}

impl<T> GdCellBlocking<T> {
    pub fn new(value: T) -> Self {
        Self {
            inner: GdCellInner::new(value),
            tracker: Arc::default(),
            changed: Arc::new(Condvar::new()),
        }
    }

    /// Returns a new shared reference to the contents of the cell.
    ///
    /// Fails if an accessible mutable reference exists on the current thread.
    ///
    /// Blocks while another thread holds an accessible mutable reference.
    pub fn borrow(&self) -> Result<RefGuardBlocking<'_, T>, Box<dyn Error>> {
        let me = thread::current().id();
        let mut tracker = self.tracker.lock().unwrap();

        while (self.inner.as_ref().has_accessible_mut() && tracker.top_mut_owner() != Some(me))
            || tracker.yields_to_closing(me)
        {
            tracker = self.changed.wait(tracker).unwrap();
        }

        let inner_guard = self.inner.as_ref().borrow()?;
        tracker.add_shared(me);

        Ok(RefGuardBlocking::new(
            inner_guard,
            self.changed.clone(),
            self.tracker.clone(),
        ))
    }

    /// Returns a new mutable reference to the contents of the cell.
    ///
    /// Fails if an accessible mutable reference, or a shared reference, exists on the current thread.
    ///
    /// Blocks while another thread holds an accessible mutable reference or a shared reference.
    pub fn borrow_mut(&self) -> Result<MutGuardBlocking<'_, T>, Box<dyn Error>> {
        let me = thread::current().id();
        let mut tracker = self.tracker.lock().unwrap();

        loop {
            let accessible = self.inner.as_ref().has_accessible_mut();
            // A conflict with this thread's own borrows is an error, as on one thread: waiting would never end.
            if tracker.shared_by(me) > 0 || (accessible && tracker.top_mut_owner() == Some(me)) {
                break;
            }
            if !accessible && tracker.shared_by_others(me) == 0 && !tracker.yields_to_closing(me) {
                break;
            }
            tracker = self.changed.wait(tracker).unwrap();
        }

        let inner_guard = self.inner.as_ref().borrow_mut()?;
        tracker.mut_owners.push(me);

        Ok(MutGuardBlocking::new(
            inner_guard,
            self.changed.clone(),
            self.tracker.clone(),
        ))
    }

    /// Make the current mutable borrow inaccessible, thus freeing the value up to be reborrowed again, by this thread or
    /// another one.
    ///
    /// Will error if:
    /// - There is currently no accessible mutable borrow.
    /// - There are any shared references.
    /// - `current_ref` is not equal to the pointer in `self.inner.state`.
    pub fn make_inaccessible<'cell, 'val>(
        &'cell self,
        current_ref: &'val mut T,
    ) -> Result<InaccessibleGuardBlocking<'val, T>, Box<dyn Error>>
    where
        'cell: 'val,
    {
        let tracker = self.tracker.lock().unwrap();
        let level = tracker.mut_owners.len();
        let inner = self.inner.as_ref().make_inaccessible(current_ref)?;
        // The cell is open now: wake threads already waiting for it (else one could sleep through the whole window, while
        // this thread waits for it: the deadlock the window exists to avoid).
        self.changed.notify_all();
        drop(tracker);

        Ok(InaccessibleGuardBlocking::new(
            inner,
            level,
            self.changed.clone(),
            self.tracker.clone(),
        ))
    }

    /// Returns `true` if there are any mutable or shared references, regardless of whether the mutable
    /// references are accessible or not.
    ///
    /// In particular this means that it is safe to destroy this cell and the value contained within, as no
    /// references can exist that can reference this cell.
    ///
    /// Keep in mind that in multithreaded code it is still possible for this to return true, and then the
    /// cell hands out a new borrow before it is destroyed. So we still need to ensure that this cannot
    /// happen at the same time.
    pub fn is_currently_bound(&self) -> bool {
        let _tracker = self.tracker.lock().unwrap();
        self.inner.as_ref().is_currently_bound()
    }
}

// SAFETY:
// `T` is Send so we can return a `&mut T` to it on any thread.
// We block on mutable accesses while there are other accessible references, so we can't have aliasing mutable references.
// Every change to the inner cell's state is made under `tracker`.
unsafe impl<T: Send> Sync for GdCellBlocking<T> {}

/// Which thread holds each of a cell's borrows.
#[derive(Debug, Default)]
pub(crate) struct ThreadTracker {
    /// The thread of each tracked mutable borrow, oldest first. Mutable borrows nest (the inner cell enforces it), so the
    /// last one is the accessible one when there is one.
    pub(crate) mut_owners: Vec<ThreadId>,
    /// Shared borrows per thread.
    shared: Vec<(ThreadId, usize)>,
    /// Threads waiting to close a window (dropping an inaccessible guard).
    pub(crate) closing: Vec<ThreadId>,
}

impl ThreadTracker {
    pub(crate) fn top_mut_owner(&self) -> Option<ThreadId> {
        self.mut_owners.last().copied()
    }

    pub(crate) fn shared_by(&self, thread: ThreadId) -> usize {
        self.shared
            .iter()
            .find(|(id, _)| *id == thread)
            .map_or(0, |(_, count)| *count)
    }

    pub(crate) fn shared_by_others(&self, thread: ThreadId) -> usize {
        self.shared
            .iter()
            .filter(|(id, _)| *id != thread)
            .map(|(_, count)| *count)
            .sum()
    }

    /// `true` if another thread holds a mutable borrow taken after the first `level` ones, or any shared borrow.
    pub(crate) fn others_above(&self, thread: ThreadId, level: usize) -> bool {
        self.mut_owners.iter().skip(level).any(|id| *id != thread) || self.shared_by_others(thread) > 0
    }

    /// `true` if `thread` holds no borrow and another thread is waiting to close its window: a new borrow waits, so a
    /// stream of short borrows from other threads can't keep the window's owner out.
    pub(crate) fn yields_to_closing(&self, thread: ThreadId) -> bool {
        self.closing.iter().any(|id| *id != thread) && !self.mut_owners.contains(&thread) && self.shared_by(thread) == 0
    }

    fn add_shared(&mut self, thread: ThreadId) {
        match self.shared.iter_mut().find(|(id, _)| *id == thread) {
            Some((_, count)) => *count += 1,
            None => self.shared.push((thread, 1)),
        }
    }

    pub(crate) fn remove_shared(&mut self, thread: ThreadId) {
        if let Some(index) = self.shared.iter().position(|(id, _)| *id == thread) {
            self.shared[index].1 -= 1;
            if self.shared[index].1 == 0 {
                self.shared.swap_remove(index);
            }
        }
    }
}
