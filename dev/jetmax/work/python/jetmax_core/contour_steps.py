"""Bound a same-step recapture and never repeat an already published command."""
import time


def retry_stale_step(operation, deadline, published_count, guard, record, clock=time.monotonic):
    initial_count=published_count()
    for attempt in (1,2):
        guard()
        try:
            return operation()
        except Exception as exc:
            if getattr(exc,"code",None)!="stale_frame":
                raise
            record(exc,attempt)
            if attempt==2 or published_count()!=initial_count or clock()>=deadline:
                raise

