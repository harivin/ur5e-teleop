// Pure camera-selection logic, deliberately free of DOM access so it can be
// imported by both sender.html and the node --test runner.

/**
 * Choose which camera to use from an enumerateDevices() result.
 *
 * Matching prefers deviceId, then falls back to label: deviceId can rotate
 * across browser profiles, while labels are stable for a fixed robot rig.
 *
 * @param {Array<{deviceId: string, label: string, kind: string}>} devices
 * @param {{deviceId?: string, label?: string}|null} saved - previous choice
 * @returns {object|null} the chosen device, or null if there are no cameras
 */
export function pickCamera(devices, saved) {
  const cameras = devices.filter((d) => d.kind === 'videoinput');
  if (cameras.length === 0) return null;
  if (!saved) return cameras[0];

  const byId = cameras.find((d) => d.deviceId === saved.deviceId);
  if (byId) return byId;

  // Fall back to label, but only if it is non-empty: before permission is
  // granted every label is '', which would otherwise match arbitrarily.
  if (saved.label) {
    const byLabel = cameras.find((d) => d.label === saved.label);
    if (byLabel) return byLabel;
  }

  return cameras[0];
}

/**
 * Swap the streaming camera without renegotiating the peer connection.
 *
 * replaceTrack() can reject with InvalidModificationError when the change
 * would require negotiation, so the old track is stopped only after the swap
 * resolves. Stopping it first would blank the stream if the swap then failed.
 *
 * Returns a result object rather than throwing, and performs no UI work — the
 * caller owns every DOM consequence, including reverting the dropdown.
 *
 * @param {object} args
 * @param {function} args.getMedia - () => Promise<MediaStream>, already
 *   constrained to the desired device
 * @param {object} args.sender - RTCRtpSender for the outgoing video track
 * @param {object|null} args.oldTrack - currently streaming track, if any
 * @param {string} args.newId - deviceId being switched to (for error context)
 * @returns {Promise<{ok: true, track: object}|{ok: false, error: Error}>}
 */
export async function switchCamera({ getMedia, sender, oldTrack, newId }) {
  let newTrack;
  try {
    const stream = await getMedia();
    newTrack = stream.getVideoTracks()[0];
    if (!newTrack) {
      throw new Error(`No video track produced for device ${newId}`);
    }
  } catch (error) {
    return { ok: false, error };
  }

  try {
    await sender.replaceTrack(newTrack);
  } catch (error) {
    // The swap failed: release the track we captured but never used, and leave
    // the old one streaming so the viewer keeps seeing video.
    newTrack.stop();
    return { ok: false, error };
  }

  if (oldTrack) oldTrack.stop();
  return { ok: true, track: newTrack };
}
