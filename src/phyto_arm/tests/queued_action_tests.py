from threading import Event
from unittest.mock import Mock

from action_msgs.msg import GoalStatus
from phyto_arm.queued_action import QueuedActionServer


class FakeHandle:
    def __init__(self, goal_id, *, cancel_on_update=False):
        self.goal_id = Mock(uuid=bytes([goal_id] * 16))
        self.is_cancel_requested = False
        self.cancel_on_update = cancel_on_update
        self.status = None
        self.executed = False

    def execute(self):
        self.executed = True

    def succeed(self):
        self.status = GoalStatus.STATUS_SUCCEEDED

    def abort(self):
        self.status = GoalStatus.STATUS_ABORTED

    def _update_state(self, event):
        if self.cancel_on_update:
            self.is_cancel_requested = True
            raise RuntimeError('already canceling')
        self.is_cancel_requested = True

    def canceled(self):
        assert self.is_cancel_requested
        self.status = GoalStatus.STATUS_CANCELED


class FakeAction:
    class Result:
        pass


def test_preemption_ordering_and_guard_wakeup(monkeypatch):
    monkeypatch.setattr('phyto_arm.queued_action.ActionServer', Mock())
    node = Mock()
    wake = Mock()
    node.create_guard_condition.return_value = wake

    events = []
    first_started = Event()
    release_first = Event()
    second_done = Event()

    def execute(goal):
        gid = goal.handle.goal_id.uuid[0]
        if gid == 1:
            first_started.set()
            release_first.wait(timeout=2.0)
            goal.finish(GoalStatus.STATUS_CANCELED)
        else:
            goal.finish(GoalStatus.STATUS_SUCCEEDED)
            second_done.set()

    server = QueuedActionServer(
        node,
        FakeAction,
        'test',
        execute,
        on_accept=lambda h: events.append(('accept', h.goal_id.uuid[0])),
        on_finish=lambda h, r, t: events.append(('finish', h.goal_id.uuid[0])),
    )

    h1 = FakeHandle(1)
    h2 = FakeHandle(2)
    h3 = FakeHandle(3)
    server._accept(h1)
    worker = server.worker
    assert first_started.wait(timeout=2.0)

    # Queue h2, then supersede it with h3 before h2 ever starts
    server._accept(h2)
    server._accept(h3)
    release_first.set()
    assert second_done.wait(timeout=2.0)
    if worker is not None:
        worker.join(timeout=2.0)

    # h2 never started so it must not emit accept/finish; h1 finishes before h3 starts
    assert events == [('accept', 1), ('finish', 1), ('accept', 3), ('finish', 3)]
    assert h1.status == GoalStatus.STATUS_CANCELED
    assert h2.status == GoalStatus.STATUS_CANCELED
    assert h3.status == GoalStatus.STATUS_SUCCEEDED
    assert wake.trigger.call_count == 3


def test_cancel_state_race_tolerates_concurrent_transition(monkeypatch):
    monkeypatch.setattr('phyto_arm.queued_action.ActionServer', Mock())
    node = Mock()
    done = Event()

    def execute(goal):
        goal.finish(GoalStatus.STATUS_CANCELED)
        done.set()

    server = QueuedActionServer(node, FakeAction, 'test', execute)
    handle = FakeHandle(1, cancel_on_update=True)
    server._accept(handle)
    worker = server.worker
    assert done.wait(timeout=2.0)
    if worker is not None:
        worker.join(timeout=2.0)
    assert handle.status == GoalStatus.STATUS_CANCELED
