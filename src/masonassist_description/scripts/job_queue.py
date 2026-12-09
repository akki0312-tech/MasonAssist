#!/usr/bin/env python3
"""ROS-free transport job queue + history for MasonAssist.

Jobs are transport missions (transport_mission.MISSIONS) queued by the
operator and run back to back by mission_server.py. Rule: a failed or
operator-aborted job PAUSES the queue - the next job never starts on its own
after something went wrong; the operator reviews and resumes.

With a path, the queue, history and pause state are saved after every change
and restored on start, so they survive a mission-server restart. A job that
was running when the server stopped is not resumed: it is restored as
aborted and the queue is paused, by the same rule.
"""

import json
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from transport_mission import MISSIONS  # noqa: E402

HISTORY_MAX = 50
TIMES = ('queued_at', 'started_at', 'finished_at')


class Job:

    def __init__(self, job_id, mission, now, spec=None, points=None, label=None):
        self.id = job_id
        self.mission = mission
        self.spec = spec             # custom jobs: legs/material (else MISSIONS[mission])
        self.points = points
        self.label = label or mission
        self.status = 'queued'
        self.queued_at = now
        self.started_at = None
        self.finished_at = None
        self.reason = None
        self.replans = 0

    def to_dict(self, now):
        start = self.started_at
        end = self.finished_at if self.finished_at is not None else now
        return {
            'id': self.id,
            'mission': self.mission,
            'label': self.label,
            'status': self.status,
            'reason': self.reason,
            'replans': self.replans,
            'wait_s': round((start if start is not None else now) - self.queued_at, 1),
            'elapsed_s': None if start is None else round(end - start, 1),
        }

    def to_json(self, now):
        """Times are monotonic, meaningless after a restart: saved relative to now."""
        d = {k: getattr(self, k) for k in ('id', 'mission', 'spec', 'points', 'label', 'status', 'reason', 'replans')}
        d.update({k: None if getattr(self, k) is None else getattr(self, k) - now for k in TIMES})
        return d

    @classmethod
    def from_json(cls, d, now):
        job = cls(d['id'], d['mission'], now, d['spec'], d['points'], d['label'])
        job.status, job.reason, job.replans = d['status'], d['reason'], d['replans']
        for k in TIMES:
            setattr(job, k, None if d[k] is None else d[k] + now)
        return job


class JobQueue:

    def __init__(self, path=None, clock=time.monotonic, wall=time.time):
        self._next_id = 1
        self.queued = []
        self.current = None
        self.history = []          # newest first
        self.paused = False
        self.pause_reason = None
        self.path = path
        self.clock = clock         # the same clock as the 'now' passed in (for saving)
        self.wall = wall           # wall clock: how long the server was down
        self.restore_note = self._load() if path else None

    def _load(self):
        """Returns what was restored, for the log."""
        if not os.path.exists(self.path):
            return 'no saved queue'
        now = self.clock()
        try:
            with open(self.path) as f:
                d = json.load(f)
            saved = now - max(0.0, self.wall() - d['saved_wall'])   # the save, on this process's clock
            self.queued = [Job.from_json(j, saved) for j in d['queued']]
            self.history = [Job.from_json(j, saved) for j in d['history']]
            self.paused, self.pause_reason = d['paused'], d['pause_reason']
            self._next_id = d['next_id']
            running = Job.from_json(d['current'], saved) if d['current'] else None
        except (OSError, ValueError, KeyError, TypeError) as ex:
            os.replace(self.path, self.path + '.bad')
            path = self.path
            self.__init__(None, self.clock, self.wall)       # empty, then keep saving to the same file
            self.path = path
            return f'unreadable saved queue ({ex}) - moved to {self.path}.bad, starting empty'
        if running is not None:
            self.current = running
            self.finish(running, 'aborted', 'mission server restarted', running.replans, now)
        self._save()
        return (f'restored {len(self.queued)} queued, {len(self.history)} in history'
                + (f'; job #{running.id} was running - aborted, queue paused' if running else ''))

    def _save(self):
        if not self.path:
            return
        now = self.clock()
        d = {'saved_wall': self.wall(), 'next_id': self._next_id, 'paused': self.paused, 'pause_reason': self.pause_reason,
             'current': self.current.to_json(now) if self.current else None,
             'queued': [j.to_json(now) for j in self.queued],
             'history': [j.to_json(now) for j in self.history]}
        os.makedirs(os.path.dirname(os.path.abspath(self.path)), exist_ok=True)
        with open(self.path + '.tmp', 'w') as f:
            json.dump(d, f)
        os.replace(self.path + '.tmp', self.path)     # never a half-written file

    def add(self, mission, now, spec=None, points=None, label=None):
        """A MISSIONS name, or 'custom' with a spec (transport_mission.custom_job_spec)."""
        if spec is None and mission not in MISSIONS:
            raise ValueError(f'unknown mission {mission!r}')
        job = Job(self._next_id, mission, now, spec, points, label)
        self._next_id += 1
        self.queued.append(job)
        self._save()
        return job

    def remove(self, job_id):
        for job in self.queued:
            if job.id == job_id:
                self.queued.remove(job)
                self._save()
                return
        raise ValueError(f'job {job_id} is not queued (only queued jobs can be removed)')

    def clear(self):
        self.queued = []
        self._save()

    def pause(self, reason='paused by operator'):
        self.paused = True
        self.pause_reason = reason
        self._save()

    def resume(self):
        self.paused = False
        self.pause_reason = None
        self._save()

    def next_to_start(self):
        if self.paused or self.current is not None or not self.queued:
            return None
        return self.queued[0]

    def mark_started(self, job, now):
        self.queued.remove(job)
        job.status = 'running'
        job.started_at = now
        self.current = job
        self._save()

    def finish(self, job, status, reason, replans, now):
        job.status = status
        job.reason = reason
        job.replans = replans
        job.finished_at = now
        if self.current is job:
            self.current = None
        self.history.insert(0, job)
        del self.history[HISTORY_MAX:]
        if status in ('failed', 'aborted'):
            self.pause(f'job #{job.id} {status}: {reason}')     # saves
        else:
            self._save()

    def to_dict(self, now):
        return {
            'paused': self.paused,
            'pause_reason': self.pause_reason,
            'current': self.current.to_dict(now) if self.current else None,
            'queued': [j.to_dict(now) for j in self.queued],
            'history': [j.to_dict(now) for j in self.history],
        }
