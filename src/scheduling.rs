//! Scheduling aids for the server's own transport threads.
//!
//! Isochronous completion and URB reading wake every 125 µs–1 ms, but this
//! crate spawns those threads itself, so a host application cannot register
//! them with MMCSS. Each audio-pacing thread joins the MMCSS `Audio` class on
//! entry, or raises its own priority when MMCSS is unavailable, and the server
//! holds one 1 ms timer-resolution request for its lifetime.

#[cfg(windows)]
use windows_sys::Win32::{
    Media::{timeBeginPeriod, timeEndPeriod},
    System::Threading::{
        AvRevertMmThreadCharacteristics, AvSetMmThreadCharacteristicsW, GetCurrentThread, SetThreadPriority,
        THREAD_PRIORITY_HIGHEST,
    },
};

/// An MMCSS `Audio` registration for one audio-pacing thread.
pub(crate) struct AudioThread {
    #[cfg(windows)]
    handle: Option<*mut core::ffi::c_void>,
}

impl AudioThread {
    /// Registers the calling thread in the MMCSS `Audio` class. When MMCSS is
    /// unavailable it raises the thread's own priority instead. Neither path
    /// can fail the thread.
    pub(crate) fn enter() -> Self {
        #[cfg(windows)]
        {
            // "Audio" as a NUL-terminated UTF-16 constant.
            const TASK: [u16; 6] = [0x41, 0x75, 0x64, 0x69, 0x6f, 0];
            let mut task_index = 0u32;
            // SAFETY: TASK is NUL-terminated and task_index is writable.
            let handle = unsafe { AvSetMmThreadCharacteristicsW(TASK.as_ptr(), &mut task_index) };
            if handle.is_null() {
                // SAFETY: the pseudo-handle names the calling thread; only
                // this thread's base priority changes.
                unsafe { SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_HIGHEST) };
                Self { handle: None }
            } else {
                Self { handle: Some(handle) }
            }
        }
        #[cfg(not(windows))]
        {
            Self {}
        }
    }
}

#[cfg(windows)]
impl Drop for AudioThread {
    fn drop(&mut self) {
        if let Some(handle) = self.handle {
            // SAFETY: the handle came from AvSetMmThreadCharacteristicsW and
            // this is its only revert.
            unsafe { AvRevertMmThreadCharacteristics(handle) };
        }
    }
}

/// One 1 ms timer-resolution request, released when the owning server drops.
pub(crate) struct TimerResolution {
    #[cfg(windows)]
    _private: (),
}

impl TimerResolution {
    pub(crate) fn begin() -> Self {
        #[cfg(windows)]
        {
            // SAFETY: timeBeginPeriod has no preconditions; this guard's Drop
            // makes the matching call.
            unsafe { timeBeginPeriod(1) };
            Self { _private: () }
        }
        #[cfg(not(windows))]
        {
            Self {}
        }
    }
}

#[cfg(windows)]
impl Drop for TimerResolution {
    fn drop(&mut self) {
        // SAFETY: pairs the single timeBeginPeriod in TimerResolution::begin.
        unsafe { timeEndPeriod(1) };
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_audio_thread_guard_can_enter_and_leave_a_thread() {
        std::thread::spawn(|| {
            let _audio = AudioThread::enter();
        })
        .join()
        .unwrap();
    }

    #[test]
    fn timer_resolution_requests_release_in_lifo_order() {
        let outer = TimerResolution::begin();
        {
            let _inner = TimerResolution::begin();
        }
        drop(outer);
    }
}
