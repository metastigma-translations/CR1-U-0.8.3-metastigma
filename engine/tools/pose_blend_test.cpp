// The motion cross-fade (mdl_set_act_motion / mdl_actctl_prc / __mceActionSegment_calcBlendTransform)
// and actions with empty segments past the last node (c111's warp crystal)
#include "scene/pose.hpp"
#include "assets/battle_data.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace {
bool near(float a, float b, float e = 1e-4f) { return std::fabs(a - b) <= e; }

// One node; a constant translation x and a Z turn (Euler XYZ, turns) keyed at frames 0 and 10
cr::Action action(float tx, float turn, size_t segments = 1) {
    cr::Action a;
    a.duration = 10;
    a.segments.resize(segments);
    cr::Track t, r;
    t.type = 1, t.comps = 3, r.type = 5, r.comps = 3;
    for (float f : {0.0f, 10.0f}) {
        cr::Key k;
        k.time = f, k.mode = 1, k.n = 1;
        k.v[0] = tx;
        t.keys.push_back(k);
        k.v[0] = 0, k.v[2] = turn;
        r.keys.push_back(k);
    }
    a.segments[0] = {t, r};
    return a;
}

float zTurn(const cr::NodePose& p) { return std::atan2(p.cols[0][1], p.cols[0][0]) / 6.28318530718f; }

float rotationDistanceDegrees(const cr::NodePose& a, const cr::NodePose& b) {
    float trace = 0.0f;
    for (int c = 0; c < 3; ++c)
        for (int r = 0; r < 3; ++r) trace += a.cols[c][r] * b.cols[c][r];
    return std::acos(std::clamp((trace - 1.0f) * 0.5f, -1.0f, 1.0f)) * 57.2957795131f;
}

// One node with a constant Euler XYZ rotation (turns), keyed at frames 0 and 10.
cr::Action rotationAction(float x, float y, float z) {
    cr::Action a;
    a.duration = 10;
    a.segments.resize(1);
    cr::Track r;
    r.type = 5, r.comps = 3;
    for (float f : {0.0f, 10.0f}) {
        cr::Key k;
        k.time = f, k.mode = 1, k.n = 1;
        k.v[0] = x, k.v[1] = y, k.v[2] = z;
        r.keys.push_back(k);
    }
    a.segments[0].push_back(r);
    return a;
}

} // namespace

int main() {
    int bad = 0;
    cr::Skeleton sk;
    sk.nodes.resize(1);
    const std::vector<cr::Action> acts = {action(2, 0), action(6, 0.25f)};
    std::vector<cr::NodePose> p;
    // half and half: translations summed by weight, rotations slerped
    cr::computeBlendedLocalPoses(sk, &acts[0], 0, &acts[1], 0, 0.5f, p);
    bad += !near(p[0].t[0], 4) || !near(zTurn(p[0]), 0.125f) || !near(p[0].s[0], 1);
    // the step sequence: change -> one frame blended (time held at 0), one frame of the new at 0, then on
    cr::MotionBlend mb;
    float time = 3;
    bad += mb.step(0, time, 1, acts) || mb.under(acts) || mb.lag() != 0; // the first action: no blend
    time = 4;
    bad += mb.step(0, time, 1, acts);                   // runs
    time = 0;                                           // (a change: the caller resets the time)
    bad += !mb.step(1, time, 1, acts) || mb.under(acts) != &acts[0] || !near(mb.fromTime, 5) || !near(mb.weight(), 0.5f); // (the old at its next frame)
    bad += !mb.step(1, time, 1, acts) || mb.under(acts) || time != 0; // the new alone, still at its first frame
    bad += mb.step(1, time, 1, acts) || !near(mb.lag(), 1);          // then it runs (the caller advances it), a frame behind
    // a change made in the frame (change): blended at once with the old at its next frame, then the new
    // alone at 0, then on; a cut shows the new at 0 at once
    cr::MotionBlend now;
    time = 5;
    now.step(0, time, 1, acts);
    now.change(1, 6, false, acts);
    time = 0;
    bad += now.under(acts) != &acts[0] || !near(now.fromTime, 6) || !near(now.weight(), 0.5f) || now.lag() != 0;
    bad += !now.step(1, time, 1, acts) || now.under(acts) || time != 0 || now.lag() != 1;
    bad += now.step(1, time, 1, acts) || now.lag() != 1;
    now.change(0, 1, true, acts);
    time = 0;
    bad += now.under(acts) || now.step(0, time, 1, acts) || now.lag() != 0;
    // Anim2 on the action playing: a cut to its start
    now.restart(0, 3, 2, acts);
    bad += now.under(acts) != nullptr;
    // sub-frame updates: blended for the first frame's length only
    cr::MotionBlend fine;
    time = 0;
    fine.step(0, time, 0.25f, acts);
    fine.step(1, time, 0.25f, acts);
    int blended = 0, heldUpdates = 0;
    for (int i = 0; i < 12; ++i) {
        if (fine.under(acts)) ++blended;
        if (fine.step(1, time, 0.25f, acts)) ++heldUpdates;
    }
    bad += blended != 4 || heldUpdates != 7;
    // c111: 13 segments for 12 nodes, the last empty - segment i on node i
    cr::Skeleton s12;
    s12.nodes.resize(12);
    cr::Action spin = action(0, 0.5f, 13);
    spin.segments[3] = spin.segments[0], spin.segments[0].clear();
    bad += !cr::emptyTail(s12, spin);
    cr::computeLocalPoses(s12, &spin, 5, p);
    bad += !near(std::fabs(zTurn(p[3])), 0.5f) || !near(zTurn(p[0]), 0); // node 3 turned, node 0 at rest
    cr::Action keyedTail = spin;
    keyedTail.segments[12] = keyedTail.segments[3];
    bad += cr::emptyTail(s12, keyedTail);

    // A looping track's last partial frame interpolates back toward loopStart,
    // never into the action's non-looping tail (the battle wing / weapon snap).
    cr::Action loop;
    loop.duration = 5;
    loop.segments.resize(1);
    cr::Track move;
    move.type = 1, move.comps = 3;
    for (float f : {0.0f, 5.0f}) {
        cr::Key k;
        k.time = f, k.mode = 1, k.n = 1;
        k.v[0] = f;
        move.keys.push_back(k);
    }
    loop.segments[0].push_back(move);
    float sample[4] = {};
    bad += !cr::evaluateTrackLooped(move, 3.5f, 1.0f, 4.0f, sample) || !near(sample[0], 2.0f);
    bad += !cr::evaluateTrackLooped(move, 4.0f, 1.0f, 4.0f, sample) || !near(sample[0], 1.0f);
    bad += !cr::evaluateTrackLooped(move, 4.5f, 1.0f, 4.0f, sample) || !near(sample[0], 1.5f);
    cr::computeLocalPoses(sk, &loop, 3.5f, p, 1.0f, 4.0f);
    bad += !near(p[0].t[0], 2.0f);
    cr::computeLocalPoses(sk, &loop, 4.5f, p, 1.0f, 4.0f);
    bad += !near(p[0].t[0], 1.5f);
    // During a change, the incoming action's loop range is applied independently of the old pose.
    cr::computeBlendedLocalPoses(sk, &loop, 3.5f, &loop, 4.5f, 0.5f, p, -1.0f, -1.0f, 1.0f, 4.0f);
    bad += !near(p[0].t[0], 2.5f);

    // A turn keyed as its other Euler triple from one frame to the next ((x, y, z) and (x + 1/2, 1/2 - y, z + 1/2) turns:
    // one rotation, j001's head in its motion 3): drawn between the two frames - alone, and under a blend -, still that
    // turn, not the angles' halfway point (CR1-U #24: 169 degrees off for a moment)
    {
        cr::Action flip;
        flip.duration = 2;
        flip.segments.resize(1);
        cr::Track r;
        r.type = 5, r.comps = 3;
        const float triples[2][3] = {{0.1f, 0.2f, 0.3f}, {0.6f, 0.3f, 0.8f}};
        for (int f = 0; f < 2; ++f) {
            cr::Key k;
            k.time = float(f), k.mode = 1, k.n = 1;
            for (int c = 0; c < 3; ++c) k.v[c] = triples[f][c];
            r.keys.push_back(k);
        }
        flip.segments[0].push_back(r);
        std::vector<cr::NodePose> a, b, mid;
        cr::computeLocalPoses(sk, &flip, 0, a);
        cr::computeLocalPoses(sk, &flip, 1, b);
        const auto apart = [](const cr::NodePose& x, const cr::NodePose& y) {
            float d = 0;
            for (int c = 0; c < 3; ++c)
                for (int k = 0; k < 3; ++k) d = std::max(d, std::fabs(x.cols[c][k] - y.cols[c][k]));
            return d;
        };
        bad += apart(a[0], b[0]) > 1e-4f; // (the two triples: one turn)
        for (float t : {1.0f / 3, 0.5f, 2.0f / 3}) {
            cr::computeLocalPoses(sk, &flip, t, mid);
            bad += apart(mid[0], a[0]) > 1e-3f;
            cr::computeBlendedLocalPoses(sk, &flip, t, &flip, t, 0.5f, mid);
            bad += apart(mid[0], a[0]) > 1e-3f;
        }
        // (and a real turn between two frames: slerped - a Z turn of 0.1 keyed over one frame, a third of it a third in)
        r.keys[0].v[0] = r.keys[0].v[1] = r.keys[0].v[2] = 0, r.keys[1].v[0] = r.keys[1].v[1] = 0, r.keys[1].v[2] = 0.1f;
        flip.segments[0] = {r};
        cr::computeLocalPoses(sk, &flip, 1.0f / 3, mid);
        bad += !near(zTurn(mid[0]), 0.1f / 3);
    }


    // Omega's weapon regression: J010 action 9, node 52, frames 4 -> 5 use
    // equivalent Euler branches. Quaternion interpolation must follow the ~7-degree turn,
    // not the old near-180-degree component-wise detour.
    {
        cr::Action j010Action;
        j010Action.duration = 35.0f;
        j010Action.segments.resize(1);
        cr::Track r;
        r.type = 5, r.comps = 3;
        cr::Key frame4, frame5;
        frame4.time = 4.0f, frame4.mode = 1, frame4.n = 1;
        frame4.v[0] = 0.0f, frame4.v[1] = 0.0f, frame4.v[2] = -0.0505434126f;
        frame5.time = 5.0f, frame5.mode = 1, frame5.n = 1;
        frame5.v[0] = -0.5f, frame5.v[1] = 0.5f, frame5.v[2] = 0.4298067093f;
        r.keys = {frame4, frame5};
        j010Action.segments[0].push_back(r);
        std::vector<cr::NodePose> start, middle, end;
        cr::computeLocalPoses(sk, &j010Action, 4.0f, start);
        cr::computeLocalPoses(sk, &j010Action, 4.5f, middle);
        cr::computeLocalPoses(sk, &j010Action, 5.0f, end);
        bad += rotationDistanceDegrees(start[0], end[0]) > 8.0f;
        bad += rotationDistanceDegrees(start[0], middle[0]) > 4.0f ||
               rotationDistanceDegrees(middle[0], end[0]) > 4.0f;
    }

    // Different axes must blend as a spherical quaternion arc, not as averaged basis columns.
    {
        cr::Skeleton blendSkel;
        blendSkel.nodes.resize(1);
        const cr::Action rotateX = rotationAction(0.25f, 0, 0); // 90 degrees about X
        const cr::Action rotateZ = rotationAction(0, 0, 0.25f); // 90 degrees about Z
        std::vector<cr::NodePose> xPose, zPose, mid;
        cr::computeLocalPoses(blendSkel, &rotateX, 0, xPose);
        cr::computeLocalPoses(blendSkel, &rotateZ, 0, zPose);
        cr::computeBlendedLocalPoses(blendSkel, &rotateX, 0, &rotateZ, 0, 0.5f, mid);

        // Midpoint quaternion = (sqrt(2/3), 1/sqrt(6), 0, 1/sqrt(6)).
        const float expected[3][3] = {
            {2.0f / 3, 2.0f / 3, 1.0f / 3},
            {-2.0f / 3, 1.0f / 3, 2.0f / 3},
            {1.0f / 3, -2.0f / 3, 2.0f / 3}
        };
        for (int c = 0; c < 3; ++c)
            for (int k = 0; k < 3; ++k)
                bad += !near(mid[0].cols[c][k], expected[c][k], 2e-4f);

        // Endpoints are exact: weight 0 is the old pose; weight 1 is the new pose.
        cr::computeBlendedLocalPoses(blendSkel, &rotateX, 0, &rotateZ, 0, 0.0f, mid);
        for (int c = 0; c < 3; ++c)
            for (int k = 0; k < 3; ++k)
                bad += !near(mid[0].cols[c][k], xPose[0].cols[c][k]);
        cr::computeBlendedLocalPoses(blendSkel, &rotateX, 0, &rotateZ, 0, 1.0f, mid);
        for (int c = 0; c < 3; ++c)
            for (int k = 0; k < 3; ++k)
                bad += !near(mid[0].cols[c][k], zPose[0].cols[c][k]);

        // Match Omega's final sparse-track behavior: a participating first action with no
        // rotation channel leaves the identity quaternion as the incoming accumulator.
        cr::Action translationOnly = action(0, 0);
        translationOnly.segments[0].resize(1);
        const cr::Action halfX = rotationAction(0.125f, 0, 0); // 45 degrees: identity -> 90-degree X at 50%
        std::vector<cr::NodePose> halfXPose;
        cr::computeLocalPoses(blendSkel, &halfX, 0, halfXPose);
        cr::computeBlendedLocalPoses(blendSkel, &translationOnly, 0, &rotateX, 0, 0.5f, mid);
        for (int c = 0; c < 3; ++c)
            for (int k = 0; k < 3; ++k)
                bad += !near(mid[0].cols[c][k], halfXPose[0].cols[c][k], 2e-4f);

        // If only the second action lacks a rotation channel, the first keyed rotation remains.
        cr::computeBlendedLocalPoses(blendSkel, &rotateX, 0, &translationOnly, 0, 0.5f, mid);
        for (int c = 0; c < 3; ++c)
            for (int k = 0; k < 3; ++k)
                bad += !near(mid[0].cols[c][k], xPose[0].cols[c][k], 2e-4f);

        // With only one contributing action, it remains its own pose regardless of toWeight.
        cr::computeBlendedLocalPoses(blendSkel, nullptr, 0, &rotateX, 0, 0.25f, mid);
        for (int c = 0; c < 3; ++c)
            for (int k = 0; k < 3; ++k)
                bad += !near(mid[0].cols[c][k], xPose[0].cols[c][k]);

        // Equivalent near-opposite Z angles must take the short 20-degree path through 180 degrees.
        const cr::Action plus170 = rotationAction(0, 0, 170.0f / 360.0f);
        const cr::Action minus170 = rotationAction(0, 0, -170.0f / 360.0f);
        cr::computeBlendedLocalPoses(blendSkel, &plus170, 0, &minus170, 0, 0.5f, mid);
        bad += !near(mid[0].cols[0][0], -1.0f, 2e-4f);
        bad += std::fabs(mid[0].cols[0][1]) > 2e-4f;
        bad += !near(mid[0].cols[2][2], 1.0f, 2e-4f);
    }

    // Battle return/get-up cross-fades must hold a finished one-shot on its terminal frame.
    {
        std::vector<cr::Action> actions(2);
        actions[0].duration = 35.0f;
        actions[1].duration = 24.0f;
        cr::MotionBlend returning;
        returning.lastAction = 0;
        returning.change(1, 35.0f, false, actions);
        returning.holdFromAtEnd(actions);
        bad += returning.from != 0 || !returning.holdFromEnd || !near(returning.fromTime, 34.0f);
        float nextTime = 0.0f;
        bad += !returning.step(1, nextTime, 1.0f, actions) ||
               !returning.holdFromEnd || !near(returning.fromTime, 34.0f);
        bad += returning.step(1, nextTime, 1.0f, actions) ||
               returning.from != -1 || returning.holdFromEnd;

        // A looping outgoing clip keeps its authored loop bounds during the cross-fade.
        actions[0].duration = 5.0f;
        cr::MotionBlend looping;
        looping.lastAction = 0;
        looping.change(1, 3.5f, false, actions, 1.0f, 4.0f);
        bad += !near(looping.fromLoopStart, 1.0f) || !near(looping.fromLoopEnd, 4.0f);
        nextTime = 0.0f;
        bad += !looping.step(1, nextTime, 1.0f, actions) || !near(looping.fromTime, 1.5f);
        bad += !near(cr::interpolateLoopedTime(3.5f, 1.5f, 0.5f, 1.0f, 4.0f), 1.0f);
        bad += !near(cr::interpolateLoopedTime(3.5f, 1.5f, 0.25f, 1.0f, 4.0f), 3.75f);

        // Detecting a switch inside step() clears stale hold and loop metadata.
        cr::MotionBlend switched;
        switched.lastAction = 0;
        switched.holdFromEnd = true;
        switched.fromLoopStart = 1.0f;
        switched.fromLoopEnd = 4.0f;
        nextTime = 5.0f;
        bad += !switched.step(1, nextTime, 0.0f, actions) || switched.holdFromEnd ||
               !near(switched.fromLoopStart, -1.0f) || !near(switched.fromLoopEnd, -1.0f);
        // Switching to another slot that resolves to the same action is not a pose transition.
        cr::MotionBlend sameAction;
        sameAction.lastAction = 0;
        sameAction.change(0, 5.0f, false, actions);
        bad += sameAction.from != -1 || sameAction.under(actions) != nullptr;

        // Omega's battle-slot begin() leaves an active transition intact when a new slot
        // resolves to the same action; it must not drop the outgoing pose for one frame.
        cr::MotionBlend repeatedSameAction;
        repeatedSameAction.lastAction = 0;
        repeatedSameAction.change(1, 3.0f, false, actions);
        repeatedSameAction.since = 0.5f;
        repeatedSameAction.change(1, 4.0f, false, actions);
        bad += repeatedSameAction.from != 0 || !near(repeatedSameAction.fromTime, 3.0f) ||
               !near(repeatedSameAction.since, 0.5f);
        repeatedSameAction.change(1, 4.0f, true, actions); // a hard cut still clears it
        bad += repeatedSameAction.from != -1 || !near(repeatedSameAction.since, cr::MotionBlend::kFrames);

        // Native DF4 >= 0x2710 is restricted to the in-place slot-9 continuation.
        bad += !cr::battleDirectNext(9, true);
        bad += cr::battleDirectNext(8, true) || cr::battleDirectNext(9, false);
        std::vector<cr::Action> directActions(2);
        directActions[0].duration = 35.0f;
        directActions[1].duration = 24.0f;
        cr::MotionBlend directNext;
        directNext.lastAction = 0;
        directNext.lastTime = 35.0f;
        directNext.change(1, 35.0f, cr::battleDirectNext(9, true), directActions);
        bad += directNext.from != -1 || directNext.under(directActions) != nullptr ||
               directNext.lastAction != 1 || directNext.changed ||
               !near(directNext.since, cr::MotionBlend::kFrames);
        // The next explicit action change must still know the directly-installed idle action.
        directNext.change(0, 0.0f, false, directActions);
        bad += directNext.from != 1 || directNext.under(directActions) != &directActions[1] ||
               !near(directNext.weight(), 0.5f);

        bad += !cr::battleHoldFinishedOneShotForIdle(0, 0, 18.0f, 18.0f);
        bad += cr::battleHoldFinishedOneShotForIdle(0, 0, 17.0f, 18.0f);
        bad += cr::battleHoldFinishedOneShotForIdle(3, 0, 18.0f, 18.0f);
        bad += cr::battleHoldFinishedOneShotForIdle(0, 0, 18.0f, 0.0f);

        // If the attack clip ends before the battle counter releases the backward return,
        // keep its terminal pose instead of inserting the idle slot.
        bad += !cr::battleHoldAttackForDelayedReturn(3, 3, true, 24, 23);
        bad += cr::battleHoldAttackForDelayedReturn(3, 3, false, 24, 23);
        bad += cr::battleHoldAttackForDelayedReturn(3, 3, true, 23, 23);
        bad += cr::battleHoldAttackForDelayedReturn(0, 3, true, 24, 23);

        // Model the existing -3 continuation: wait on the final attack frame, then blend
        // into the return from that same terminal frame (never from attack frame zero).
        std::vector<cr::Action> delayedActions(2);
        delayedActions[0].duration = 35.0f;
        delayedActions[1].duration = 24.0f;
        const int delayedThen = cr::battleHoldAttackForDelayedReturn(3, 3, true, 24, 20) ? -3 : 3;
        bad += delayedThen != -3;
        float delayedTime = 34.0f;
        for (int tick = 0; tick < 4; ++tick)
            if (delayedThen == -3) delayedTime = std::min(delayedTime + 1.0f, 34.0f);
        bad += !near(delayedTime, 34.0f);
        cr::MotionBlend delayedReturn;
        delayedReturn.lastAction = 0;
        delayedReturn.change(1, delayedTime, false, delayedActions);
        delayedReturn.holdFromAtEnd(delayedActions);
        bad += !near(delayedReturn.fromTime, 34.0f) || !delayedReturn.holdFromEnd;
        float delayedReturnTime = 0.0f;
        bad += !delayedReturn.step(1, delayedReturnTime, 1.0f, delayedActions) ||
               !near(delayedReturn.fromTime, 34.0f);
    }

    std::printf("pose blend: weighted sum, slerp, 2-frame change, changes in the frame, cuts, sub-frame steps, loop boundary, a turn keyed "
                "as its other Euler triple, empty tail; %d problems\n", bad);
    return bad ? 1 : 0;
}
