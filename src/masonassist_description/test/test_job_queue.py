import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "scripts"))

from job_queue import HISTORY_MAX, JobQueue  # noqa: E402


def _start_next(q, now):
    job = q.next_to_start()
    if job is not None:
        q.mark_started(job, now)
    return job


def test_jobs_run_in_fifo_order_one_at_a_time():
    q = JobQueue()
    a = q.add('bricks_to_building', 0.0)
    b = q.add('blocks_to_scaffold', 1.0)
    assert _start_next(q, 2.0) is a
    assert q.next_to_start() is None            # one running already
    q.finish(a, 'complete', None, 0, 10.0)
    assert not q.paused
    assert _start_next(q, 10.0) is b


def test_unknown_mission_rejected():
    with pytest.raises(ValueError):
        JobQueue().add('make_tea', 0.0)


def test_remove_and_clear_only_touch_queued_jobs():
    q = JobQueue()
    a = q.add('bricks_to_building', 0.0)
    b = q.add('blocks_to_scaffold', 0.0)
    c = q.add('bricks_to_building', 0.0)
    _start_next(q, 1.0)                         # a running
    with pytest.raises(ValueError):
        q.remove(a.id)
    q.remove(b.id)
    assert [j.id for j in q.queued] == [c.id]
    q.clear()
    assert q.queued == [] and q.current is a


@pytest.mark.parametrize('status', ['failed', 'aborted'])
def test_failure_or_abort_pauses_queue_until_resumed(status):
    q = JobQueue()
    a = q.add('bricks_to_building', 0.0)
    b = q.add('blocks_to_scaffold', 0.0)
    _start_next(q, 1.0)
    q.finish(a, status, 'something went wrong', 2, 50.0)
    assert q.paused and f'job #{a.id} {status}' in q.pause_reason
    assert q.next_to_start() is None
    q.resume()
    assert _start_next(q, 60.0) is b


def test_operator_pause_holds_next_job():
    q = JobQueue()
    q.add('bricks_to_building', 0.0)
    q.pause()
    assert q.next_to_start() is None
    q.resume()
    assert q.next_to_start() is not None


def test_history_newest_first_and_capped():
    q = JobQueue()
    for i in range(HISTORY_MAX + 5):
        j = q.add('bricks_to_building', float(i))
        _start_next(q, float(i))
        q.finish(j, 'complete', None, 0, float(i) + 1)
    assert len(q.history) == HISTORY_MAX
    assert q.history[0].id == HISTORY_MAX + 5


def test_to_dict_timings():
    q = JobQueue()
    a = q.add('bricks_to_building', 10.0)
    q.add('blocks_to_scaffold', 10.0)
    _start_next(q, 15.0)
    d = q.to_dict(25.0)
    assert d['current']['wait_s'] == 5.0 and d['current']['elapsed_s'] == 10.0
    assert d['queued'][0]['wait_s'] == 15.0 and d['queued'][0]['elapsed_s'] is None
    q.finish(a, 'complete', None, 1, 40.0)
    h = q.to_dict(99.0)['history'][0]
    assert h['status'] == 'complete' and h['elapsed_s'] == 25.0 and h['replans'] == 1


def test_custom_job_keeps_spec_points_and_label():
    from transport_mission import custom_job_spec
    spec, points, label = custom_job_spec((4.5, -1.5), 'scaffold')
    q = JobQueue()
    job = q.add('custom', 0.0, spec=spec, points=points, label=label)
    assert job.spec is spec and job.points == {'pickup': (4.5, -1.5)}
    assert q.to_dict(1.0)['queued'][0]['label'] == 'custom: (4.5, -1.5) → scaffold'
    assert q.add('bricks_to_building', 0.0).to_dict(0.0)['label'] == 'bricks_to_building'


def test_custom_without_spec_rejected():
    with pytest.raises(ValueError):
        JobQueue().add('custom', 0.0)


class _Clock:
    def __init__(self, t=100.0):
        self.t = t

    def __call__(self):
        return self.t


def test_saved_queue_survives_a_restart(tmp_path):
    from transport_mission import custom_job_spec
    path, clock, wall = str(tmp_path / 'q.json'), _Clock(), _Clock(1e9)
    q = JobQueue(path=path, clock=clock, wall=wall)
    q.add('bricks_to_building', clock.t)
    _start_next(q, clock.t)
    clock.t += 20.0
    q.finish(q.current, 'complete', None, 1, clock.t)
    spec, points, label = custom_job_spec((4.5, -1.5), 'scaffold')
    q.add('custom', clock.t, spec=spec, points=points, label=label)
    q.add('blocks_to_scaffold', clock.t)
    q.pause()

    clock.t = 5000.0                                     # a new process, a new clock
    wall.t += 60.0                                       # down for a minute
    r = JobQueue(path=path, clock=clock, wall=wall)
    assert r.restore_note == 'restored 2 queued, 1 in history'
    assert [j.label for j in r.queued] == [label, 'blocks_to_scaffold']
    assert r.queued[0].points == {'pickup': [4.5, -1.5]}
    assert [tuple(leg) for leg in r.queued[0].spec['legs']] == [tuple(leg) for leg in spec['legs']]
    done = r.to_dict(clock.t)['history'][0]
    assert (done['status'], done['elapsed_s'], done['replans']) == ('complete', 20.0, 1)
    assert r.to_dict(clock.t)['queued'][0]['wait_s'] == 60.0      # the downtime counts as waiting
    assert r.paused and r.pause_reason == 'paused by operator'
    assert r.add('bricks_to_building', clock.t).id == 4


def test_job_running_at_restart_is_aborted_and_pauses(tmp_path):
    path, clock, wall = str(tmp_path / 'q.json'), _Clock(), _Clock(1e9)
    q = JobQueue(path=path, clock=clock, wall=wall)
    q.add('bricks_to_building', clock.t)
    q.add('blocks_to_scaffold', clock.t)
    _start_next(q, clock.t)
    clock.t += 30.0
    wall.t += 30.0
    q.add('bricks_to_building', clock.t)                 # last save while job #1 runs, 30 s in
    wall.t += 15.0                                       # the server dies 15 s later

    clock.t = 7.0
    r = JobQueue(path=path, clock=clock, wall=wall)
    assert r.current is None and r.next_to_start() is None
    h = r.to_dict(clock.t)['history'][0]
    assert (h['id'], h['status'], h['reason'], h['elapsed_s']) == (1, 'aborted', 'mission server restarted', 45.0)
    assert r.paused and 'mission server restarted' in r.pause_reason
    assert 'job #1 was running' in r.restore_note
    assert JobQueue(path=path, clock=clock, wall=wall).history[0].status == 'aborted'    # and that was saved


def test_unreadable_saved_queue_starts_empty(tmp_path):
    path = tmp_path / 'q.json'
    path.write_text('{not json')
    q = JobQueue(path=str(path), clock=_Clock())
    assert q.queued == [] and 'unreadable' in q.restore_note
    assert (tmp_path / 'q.json.bad').exists()
    q.add('bricks_to_building', 0.0)                     # still saving to the same file
    assert JobQueue(path=str(path), clock=_Clock()).queued[0].mission == 'bricks_to_building'


def test_no_path_writes_nothing(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    q = JobQueue()
    q.add('bricks_to_building', 0.0)
    q.pause()
    assert list(tmp_path.iterdir()) == [] and q.restore_note is None
