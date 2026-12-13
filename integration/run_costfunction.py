"""NDJSON adapter. stdin is a trusted local integration transport.
Control commands must not be exposed to untrusted data publishers.
An undecodable or oversized record can contain a withdrawal: fail closed.
"""
import argparse,json,sys
from m4_costfunction import CostFunction,DafnyKernel,PythonKernel,ContractError,DEFAULT_MAX_BATCH_BYTES


def unique_object(pairs):
    """Reject any repeated decoded JSON member name, including identical values.

    object_pairs_hook runs for every object before a dictionary is produced.
    Never trust graph scope, revision, or control fields in ambiguous JSON.
    """
    obj = {}
    for key, value in pairs:
        if key in obj:
            raise ContractError('duplicate JSON field name')
        obj[key] = value
    return obj


def emit(result):
    print(json.dumps(result,allow_nan=False,separators=(',',':')),flush=True)


def main():
    p=argparse.ArgumentParser(); p.add_argument('--backend',choices=['dafny','python'],default='dafny')
    p.add_argument('--cache-capacity',type=int,default=1024); p.add_argument('--max-batch-bytes',type=int,default=DEFAULT_MAX_BATCH_BYTES)
    p.add_argument('--rotation-cost-per-rad',type=float,default=None,help='Explicit positive normalized rotation cost; required to price ROTATE edges')
    p.add_argument('--max-poses',type=int,default=4096); p.add_argument('--cache-pose-budget',type=int,default=32768); a=p.parse_args()
    core=DafnyKernel() if a.backend=='dafny' else PythonKernel()
    service=CostFunction(kernel=core,cache_capacity=a.cache_capacity,max_batch_bytes=a.max_batch_bytes,max_poses=a.max_poses,cache_pose_budget=a.cache_pose_budget,rotation_cost_per_rad=a.rotation_cost_per_rad)
    stream=sys.stdin.buffer
    while True:
        # Limit bytes before UTF-8 decoding or JSON parsing. Never accumulate
        # an entire oversized line; discard its remainder in bounded chunks.
        line=stream.readline(a.max_batch_bytes+1)
        if not line: break
        if len(line)>a.max_batch_bytes:
            emit(service.transport_fault('input line exceeds byte limit'))
            while line and not line.endswith(b'\n'):
                line=stream.readline(min(65536,a.max_batch_bytes+1))
            continue
        try:
            msg=json.loads(line.decode('utf-8'), object_pairs_hook=unique_object)
            if not isinstance(msg,dict): raise ContractError('expected message object')
            if msg.get('control')=='SELECT_GRAPH':
                service.select_graph(msg.get('graph_id')); result={'status':'GRAPH_SELECTED','graph_id':service.graph_id,'backend':core.name,'replace_old_graph':True}
            elif msg.get('control')=='RESYNC': result=service.process(msg.get('snapshot'),authorized_resync=True)
            else: result=service.process(msg)
        except (ContractError,ValueError,TypeError,RecursionError,OverflowError) as e:
            result=service.transport_fault(str(e))
        emit(result)
if __name__=='__main__': main()
