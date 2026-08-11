import test from 'node:test';
import assert from 'node:assert/strict';
import { switchCamera } from './camera.js';

// Minimal stand-in for a MediaStreamTrack: records whether stop() was called.
function fakeTrack(label = 'track') {
  return { label, stopped: false, stop() { this.stopped = true; } };
}

// Minimal stand-in for RTCRtpSender.
function fakeSender(replaceResult) {
  return {
    calls: [],
    replaceTrack(track) {
      this.calls.push(track);
      return replaceResult instanceof Error
        ? Promise.reject(replaceResult)
        : Promise.resolve();
    },
  };
}

// Minimal stand-in for getUserMedia: resolves to a stream yielding newTrack.
function fakeGetMedia(newTrack) {
  return async () => ({ getVideoTracks: () => [newTrack] });
}

test('switchCamera stops the old track once the swap succeeds', async () => {
  const oldTrack = fakeTrack('old');
  const newTrack = fakeTrack('new');
  const sender = fakeSender(null);

  const result = await switchCamera({
    getMedia: fakeGetMedia(newTrack),
    sender,
    oldTrack,
    newId: 'device-b',
  });

  assert.equal(result.ok, true);
  assert.equal(result.track, newTrack);
  assert.equal(oldTrack.stopped, true, 'old track must be released after a successful swap');
  assert.equal(newTrack.stopped, false, 'new track must stay live');
  assert.deepEqual(sender.calls, [newTrack]);
});

test('switchCamera leaves the old track running when replaceTrack rejects', async () => {
  const oldTrack = fakeTrack('old');
  const newTrack = fakeTrack('new');
  const rejection = new Error('InvalidModificationError');
  const sender = fakeSender(rejection);

  const result = await switchCamera({
    getMedia: fakeGetMedia(newTrack),
    sender,
    oldTrack,
    newId: 'device-b',
  });

  assert.equal(result.ok, false);
  assert.equal(result.error, rejection);
  assert.equal(oldTrack.stopped, false, 'old track must keep streaming so the view does not blank');
  assert.equal(newTrack.stopped, true, 'the unused new track must be released');
});

test('switchCamera reports a getUserMedia failure without disturbing the old track', async () => {
  const oldTrack = fakeTrack('old');
  const failure = new Error('NotReadableError');
  const sender = fakeSender(null);

  const result = await switchCamera({
    getMedia: async () => { throw failure; },
    sender,
    oldTrack,
    newId: 'device-b',
  });

  assert.equal(result.ok, false);
  assert.equal(result.error, failure);
  assert.equal(oldTrack.stopped, false);
  assert.deepEqual(sender.calls, [], 'replaceTrack must not be called when capture fails');
});
