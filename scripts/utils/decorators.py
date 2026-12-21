#!/usr/bin/env python3

"""
░█▀▄░█▀▀░█▀▀░█▀█░█▀▄░█▀█░▀█▀░█▀█░█▀▄░█▀▀
░█░█░█▀▀░█░░░█░█░█▀▄░█▀█░░█░░█░█░█▀▄░▀▀█
░▀▀░░▀▀▀░▀▀▀░▀▀▀░▀░▀░▀░▀░░▀░░▀▀▀░▀░▀░▀▀▀

decorators.py - Small decorators: the transmitter mode guard and the rate limiter used by the 60 Hz loops.
"""

import time


# ─────────────────────────────────────────────────────────────────────────────
# Decorator that only runs the wrapped method when the transmitter mode matches
# ─────────────────────────────────────────────────────────────────────────────
def requires(mode):
    # ─────────────────────────────────────────────────────────────────────────
    # Wrap the target method with a mode check
    # ─────────────────────────────────────────────────────────────────────────
    def decorator(func):
        # ─────────────────────────────────────────────────────────────────────
        # Call the method only when the mode matches, otherwise raise
        # ─────────────────────────────────────────────────────────────────────
        def wrapper(self, *args):
            if self.mode == mode:
                return func(self, *args)
            else: 
                raise AttributeError(f"'{func.__name__}' method is not enabled")
        return wrapper
    return decorator


# ─────────────────────────────────────────────────────────────────────────────
# Decorator that throttles the wrapped function to the configured rate
# ─────────────────────────────────────────────────────────────────────────────
def set_rate(rate):
    period = 1.0 / float(rate)

    # ─────────────────────────────────────────────────────────────────────────
    # Wrap the target function with a deadline-based rate limiter (no drift)
    # ─────────────────────────────────────────────────────────────────────────
    def decorator(func):
        next_deadline = [None]

        def wrapper(*args):
            start = time.perf_counter()
            deadline = next_deadline[0]
            if deadline is None or start > deadline + period:
                deadline = start
            result = func(*args)
            next_deadline[0] = deadline + period
            remaining = next_deadline[0] - time.perf_counter()
            if remaining > 0:
                time.sleep(remaining)
            return result

        wrapper.rate = rate
        return wrapper
    return decorator
