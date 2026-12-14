import { useCallback, useState } from 'react';

import { summarizeCommandResult } from './fleetUi';


// One in-flight fleet command at a time, with feedback the operator can read.
export default function useFleetCommand(onDone = null) {
  const [busyKey, setBusyKey] = useState('');
  const [feedback, setFeedback] = useState(null);

  const run = useCallback(async (key, fn) => {
    setBusyKey(key);
    try {
      setFeedback(summarizeCommandResult(await fn()));
      if (onDone) await onDone();
    } catch (err) {
      setFeedback({ level: 'danger', text: err?.message || 'Gửi lệnh thất bại.' });
    } finally {
      setBusyKey('');
    }
  }, [onDone]);

  return { busyKey, feedback, setFeedback, run };
}
