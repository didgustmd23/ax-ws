"""Run schema-constrained inference using a local model or configured command."""

import json
from pathlib import Path
import subprocess
from urllib.request import ProxyHandler, Request, build_opener

from .planning import SCHEMA

PROMPT = Path(__file__).with_name('PROMPT.md').read_text(encoding='utf-8')


def infer(command, model, payload, timeout):
    if model and not command:
        body = dict(model=model, stream=False, format=SCHEMA, options={'temperature': 0},
                    messages=[{'role': 'system', 'content': PROMPT},
                              {'role': 'user', 'content': json.dumps(
                                  {key: payload[key] for key in ('schema', 'context', 'snapshot')})}])
        request = Request('http://127.0.0.1:11434/api/chat', data=json.dumps(body).encode(),
                          headers={'Content-Type': 'application/json'})
        with build_opener(ProxyHandler({})).open(request, timeout=timeout) as response:
            raw = response.read(256_001)
        if len(raw) > 256_000:
            raise ValueError('Inference draft exceeds the permitted size')
        answer = json.loads(raw)
        return json.loads(answer['message']['content'])
    if not command:
        return {'decision': 'NO_ACTION', 'snapshot_id': payload['snapshot']['snapshot_id'],
                'explanation': 'No inference adapter configured'}
    response = subprocess.run(command, input=json.dumps(payload), capture_output=True,
                              encoding='utf-8', timeout=timeout, check=True)
    if len(response.stdout) > 256_000:
        raise ValueError('Inference draft exceeds the permitted size')
    return json.loads(response.stdout)
