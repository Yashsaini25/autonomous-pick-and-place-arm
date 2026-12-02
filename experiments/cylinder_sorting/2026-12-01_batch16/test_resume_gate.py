"""An unfinished reset must not mark the next sample attempted."""
import json,tempfile
from pathlib import Path
from unittest.mock import patch
import batch_runner as b
with tempfile.TemporaryDirectory() as directory:
 root=Path(directory);(root/'qualifying_summary.json').write_text('{"outcome":"SUCCESS"}')
 progress=root/'progress.json';before={'next_sample':6,'in_progress':None,'automatic_recoveries':0}
 progress.write_text(json.dumps(before))
 with patch.object(b,'HERE',root),patch.object(b,'PROGRESS',progress),patch.object(b.w,'INSTANCE_RESET_READY',False),\
      patch.object(b.rclpy,'init',lambda **k:None),patch.object(b.rclpy,'shutdown',lambda:None):
  try:b.main(False)
  except RuntimeError as error:assert 'not validated' in str(error)
  else:raise AssertionError('Unfinished reset allowed evaluation')
 assert json.loads(progress.read_text())==before
print('unfinished reset blocks before sample 6 is marked attempted: PASS')
