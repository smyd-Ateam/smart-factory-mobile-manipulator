from mm_task_manager.lifecycle_query import LifecycleQuery


def test_first_question_is_due_at_once():
    q = LifecycleQuery()
    assert q.active is None
    assert q.due(0.1)


def test_asks_every_second_while_answered():
    q = LifecycleQuery()
    q.answer(q.sent(1.0), False)
    assert q.active is False
    assert not q.due(1.9)
    assert q.due(2.0)


def test_does_not_ask_again_while_waiting():
    q = LifecycleQuery()
    q.sent(1.0)
    assert q.waiting
    assert not q.due(2.9)


def test_asks_again_when_response_is_lost():
    q = LifecycleQuery()
    q.sent(1.0)
    assert q.due(3.0)
    q.answer(q.sent(3.0), True)
    assert (q.active, q.waiting) == (True, False)


def test_keeps_asking_when_every_response_is_lost():
    q = LifecycleQuery()
    for t in (1.0, 3.0, 5.0, 7.0):
        assert q.due(t)
        q.sent(t)
        assert not q.due(t + 1.9)
    assert q.active is None


def test_late_answer_is_used():
    # 응답이 항상 2 s보다 늦어도 시작할 수 있어야 함
    q = LifecycleQuery()
    first = q.sent(1.0)
    q.sent(3.0)
    q.answer(first, True)
    assert q.active is True
    assert q.waiting                    # 두 번째 답은 아직


def test_old_answer_does_not_overwrite_newer_one():
    q = LifecycleQuery()
    first = q.sent(1.0)
    q.answer(q.sent(3.0), True)
    q.answer(first, False)
    assert q.active is True
