"""No real robot access: one-shot posture transactions and cancellation races."""
import socket
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import Mock
import pytest
from m20_follow.auto_follow import AutoFollow
from m20_follow.transport import M20Session, POSTURE, Decoder
from m20_follow.follow_mode import FollowMode
from m20_follow.straight_test import StraightTest
from test_native import ready, settings
from test_follow_mode import callback_class


def resting(now=100., **changes):
    return replace(ready(now), mode=0, gait=0, motion=0, **changes)


def make_session(tmp_path):
    auto=AutoFollow({'enabled':True,'exclusive_control':True},tmp_path/'stop.json')
    session=M20Session('unused',1,settings=settings(straight_test_enabled=True))
    return auto,session


def sample(auto,session,now,*,target=True,pair=None,state=None,active=False):
    state=resting(now) if state is None else state
    session._state=state
    return auto.stand_step(now,state,session,target_ok=target,
        pair_at=now if pair is None else pair,active=active)


def acquire(auto,session):
    for i in range(11):sample(auto,session,100.+i*.1)


@pytest.mark.parametrize('motion',[0,4])
def test_one_posture_packet_then_fresh_rl_and_reacquisition(tmp_path,motion):
    auto,session=make_session(tmp_path)
    for i in range(11):
        now=100.+i*.1
        sample(auto,session,now,state=replace(resting(now),motion=motion))
    assert session.stand_status()=='queued'
    wire,peer=socket.socketpair()
    try:
        session._stand_tick(wire,101.01)
        packet=Decoder().feed(peer.recv(4096))[0]
        assert (packet['Type'],packet['Command'])==POSTURE
        assert packet['Items']=={'MotionParam':1}
        session._stand_tick(wire,101.02)
        peer.settimeout(.01)
        with pytest.raises(TimeoutError):peer.recv(4096)
        # Rising/stand state cannot prematurely release forward control.
        assert sample(auto,session,101.1,state=replace(resting(101.1),motion=1))
        assert auto.stand_started is not None
        assert sample(auto,session,101.2,state=replace(resting(101.2),motion=17,gait=0x1001))
        assert auto.reason=='stand_complete' and auto.first is None
        assert session.permitted_test_axes(101.2)==(0.,0.)
    finally:wire.close();peer.close()


def test_repeated_frame_or_target_gap_cannot_trigger(tmp_path):
    auto,session=make_session(tmp_path)
    for i in range(20):sample(auto,session,100.+i*.1,pair=100.)
    assert session.stand_status()=='not_requested'
    for i in range(7):sample(auto,session,103.+i*.1)
    sample(auto,session,103.7,target=False)
    for i in range(7):sample(auto,session,103.8+i*.1)
    assert session.stand_status()=='not_requested'


@pytest.mark.parametrize('changes',[{'hes':1},{'charge':1},{'sleep':1},{'mode':1},
    {'motion':2},{'motion':3},{'motion':4097},{'vx':.1},{'vy':None},
    {'connected':False},{'error':'fault'},{'basic_at':90.},{'motion_at':90.}])
def test_unsafe_states_never_queue_stand(tmp_path,changes):
    auto,session=make_session(tmp_path)
    for i in range(15):
        now=100.+i*.1
        sample(auto,session,now,state=replace(resting(now),**changes))
    assert session.stand_status()=='not_requested'


@pytest.mark.parametrize('disabled',['enabled','exclusive','inhibited','active','cooldown','reacquire'])
def test_permission_and_manual_cooldown_are_preserved(tmp_path,disabled):
    auto,session=make_session(tmp_path)
    if disabled in ('enabled','exclusive'):setattr(auto,disabled,False)
    if disabled=='inhibited':auto.inhibit('operator_disarmed')
    if disabled=='cooldown':auto.cooldown_until=110.
    if disabled=='reacquire':auto.await_reacquire=True
    for i in range(15):sample(auto,session,100.+i*.1,active=disabled=='active')
    assert session.stand_status()=='not_requested'


@pytest.mark.parametrize('fault',['cancel','emergency','stale','expired','mode','moving'])
def test_socket_thread_rechecks_and_cancel_wins(tmp_path,fault):
    auto,session=make_session(tmp_path);acquire(auto,session)
    now=101.01
    if fault=='cancel':session.stop_test(now)
    if fault=='emergency':session._state=replace(session._state,hes=1)
    if fault=='stale':session._state=replace(session._state,motion_at=99.)
    if fault=='expired':now=101.3
    if fault=='mode':session._state=replace(session._state,mode=1)
    if fault=='moving':session._state=replace(session._state,vx=.1)
    wire,peer=socket.socketpair();peer.settimeout(.01)
    try:
        session._stand_tick(wire,now)
        with pytest.raises(TimeoutError):peer.recv(4096)
    finally:wire.close();peer.close()


@pytest.mark.parametrize('fault',['timeout','target_loss','damping'])
def test_failed_stand_latches_and_does_not_retry(tmp_path,fault):
    auto,session=make_session(tmp_path);acquire(auto,session)
    session._stand_request=None;session.stand_result='sent'
    now=116.1 if fault=='timeout' else 101.1
    state=resting(now)
    if fault=='damping':state=replace(state,motion=2)
    sample(auto,session,now,target=fault!='target_loss',state=state)
    assert auto.inhibited
    for i in range(15):sample(auto,session,117.+i*.1)
    assert session._stand_request is None
    assert AutoFollow({'enabled':True,'exclusive_control':True},auto.path).inhibited


@pytest.mark.parametrize('name,mode,gait',[('assist',2,4097),('normal',0,4097),('normal_stairs',0,4099)])
def test_real_callback_stands_before_mode_gait_and_follow(tmp_path,name,mode,gait):
    node=callback_class()();node.auto,node.session=make_session(tmp_path)
    node.follow_mode=FollowMode(tmp_path/'mode.json');node.follow_mode.save(name)
    node.auto.follow_mode=mode;node.session.follow_mode=mode;node.session.follow_gait=gait
    node.auto_owned_mode=False;node.straight=StraightTest(5435,5435)
    node.test_target_reason=None;node.test_allowed=lambda:True
    node.start_follow=Mock(return_value=SimpleNamespace(success=True))
    for i in range(12):
        now=100.+i*.1;node.session._state=resting(now)
        node.straight.direction_context={'phase':'front','pair_at':now,'A_distance_m':3.,
            'B_distance_m':2.,'B_azimuth_deg':0.,'B_elevation_deg':0.}
        node.automatic_tick(now,node.session.state())
    assert node.session.stand_status()=='queued'
    assert node.session.assist_status()=='not_requested'
    node.start_follow.assert_not_called()
    node.session._stand_request=None;node.session.stand_result='sent'
    for i in range(15):
        now=101.2+i*.1
        node.session._state=replace(ready(now),mode=mode,gait=gait,stationary_since=100.)
        node.straight.direction_context['pair_at']=now
        node.automatic_tick(now,node.session.state())
        if node.start_follow.called:break
    node.start_follow.assert_called_once()


@pytest.mark.parametrize('enabled', [True, False])
def test_switch_persists_across_restart_resume_and_stop(tmp_path, enabled):
    auto, session = make_session(tmp_path)
    auto.inhibit('emergency_stop')
    auto.set_auto_stand(enabled)
    loaded = AutoFollow({'enabled': True, 'exclusive_control': True}, auto.path)
    assert loaded.auto_stand is enabled and loaded.inhibited
    assert loaded.reason == 'emergency_stop'
    loaded.resume()
    loaded.inhibit('operator_disarmed')
    assert AutoFollow({'enabled': True, 'exclusive_control': True}, auto.path).auto_stand is enabled


def test_disabled_switch_blocks_posture_but_keeps_normal_follow_policy(tmp_path):
    auto, session = make_session(tmp_path)
    auto.set_auto_stand(False)
    for i in range(15):
        assert not sample(auto, session, 100.+i*.1)
    assert session.stand_status() == 'not_requested'
    for i in range(15):
        now = 102.+i*.1
        action = auto.step(now, target_ok=True, pair_at=now, active=False,
                           robot_ready=True, prepare_blocker=None, mode=2, assist_status='not_requested')
    assert action == 'start'


@pytest.mark.parametrize('sent', [False, True])
def test_switch_callback_cancels_only_unsent_request_and_keeps_stop_lock(tmp_path, sent):
    node = callback_class()()
    node.auto, node.session = make_session(tmp_path)
    acquire(node.auto, node.session)
    if sent:
        node.session._stand_request = None
        node.session.stand_result = 'sent'
    response = node.disable_auto_stand(None, SimpleNamespace())
    assert response.success and not node.auto.auto_stand
    assert (node.auto.stand_started is not None) is sent
    assert node.session.stand_status() == ('sent' if sent else 'cancelled')
    if sent:
        sample(node.auto, node.session, 101.1, state=replace(resting(101.1), motion=1))
        assert node.auto.phase == 'standing'
        sample(node.auto, node.session, 101.2, state=replace(resting(101.2), motion=17))
        assert node.auto.stand_started is None
    else:
        for i in range(15):sample(node.auto, node.session, 102.+i*.1)
        assert node.session._stand_request is None
    node.auto.inhibit('operator_disarmed')
    assert node.enable_auto_stand(None, SimpleNamespace()).success
    assert node.auto.auto_stand and node.auto.inhibited and node.auto.reason == 'operator_disarmed'


def test_switch_save_failure_keeps_current_permission_and_request(tmp_path):
    from unittest.mock import patch
    node = callback_class()()
    node.auto, node.session = make_session(tmp_path)
    acquire(node.auto, node.session)
    with patch('m20_follow.auto_follow.os.replace', side_effect=OSError):
        response = node.disable_auto_stand(None, SimpleNamespace())
    assert not response.success and response.message == 'auto_stand_save_failed'
    assert node.auto.auto_stand and node.session.stand_status() == 'queued'


def test_corrupt_switch_setting_fails_closed(tmp_path):
    import json
    path = tmp_path/'stop.json'
    path.write_text(json.dumps({'inhibited':False, 'auto_stand':'false'}))
    auto = AutoFollow({'enabled':True, 'exclusive_control':True}, path)
    assert auto.inhibited and not auto.auto_stand
