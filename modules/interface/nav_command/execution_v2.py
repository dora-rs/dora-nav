"""Serialized private /2 relay. No sockets, robot drivers or inferred acknowledgements.

All returned outputs must be emitted in order. prepare is an internal stage;
only a matching final reply completes an RPC. A timeout does not undo delivery.
"""
from copy import deepcopy
import hmac
import uuid
from execution_wire import parse_message, encode_message, uint64
from execution_journal import execution_identity, ident, JournalCapacity


def checked(kind, value):
    return parse_message(kind, encode_message(kind, value)).value


class OperationCapacity(ValueError):
    pass


class ExecutionRelayV2:
    protocol = 'nav-exec/2'

    def __init__(self, registry, journal, config, *, api_capabilities=None):
        self.registry, self.journal, self.config = registry, journal, deepcopy(config)
        # nav_api 1.5: () -> the capabilities dict, added to the describe as "api_capabilities" (optional, additive)
        if api_capabilities is not None and not callable(api_capabilities):
            raise ValueError('api_capabilities must be callable')
        self.api_capabilities = api_capabilities
        if not isinstance(config['token'], str) or not config['token'] or len(config['token']) > 8192:
            raise ValueError('explicit credential required')
        for key in ('relay_timeout_ns', 'startup_timeout_ns', 'tick_timeout_ns', 'max_pending', 'max_operations', 'health_max_ttl_ns', 'gate_state_timeout_ns'):
            if type(config[key]) is not int or not 0 < config[key] < 2**64:
                raise ValueError('positive bounded config: ' + key)
        if config['max_pending'] > 64 or config['max_operations'] > 4096:
            raise ValueError('relay capacity')
        if type(config['simulated']) is not bool or config['simulated'] != registry.manifest['simulated']:
            raise ValueError('simulation mode')
        if journal.backend_instance != registry.graph_id or journal.boot_id != registry.boot_id:
            raise ValueError('registry/journal identity')
        self.binding = None
        self.ready = False
        self.failed = False
        self.pending = {}
        self._operations = {}
        self._prepared = set()
        self._aborted = set()
        self._startup = None
        self._startup_request = None
        self._startup_deadline = None
        self._startup_last_emit = 0
        self._initial_fence = None
        self._last_now = None
        self._last_tick = None
        self._last_gate_seen = None
        self._gate_probe = None
        self._health_sequence = 0
        self._health_until = 0
        self._outputs = []
        self._replies = []

    def _take(self):
        result = self._outputs, self._replies
        self._outputs, self._replies = [], []
        return result

    def _reply(self, peer, rid, ok, value=None, error=None):
        r = dict(v=self.protocol, id=rid, ok=ok, value=deepcopy(value))
        if error: r['error'] = error
        self._replies.append((peer, r))

    def _emit(self, port, payload):
        self._outputs.append((port, deepcopy(payload)))

    def _control(self, op, params, gate_id=None):
        c = dict(id=gate_id or str(uuid.uuid4()), op=op, params=deepcopy(params))
        self._emit('execution_control', c)
        return c

    def _scope(self, value):
        return self.binding is not None and value['binding'] == self.binding and value['simulated'] == self.config['simulated']

    def _remember(self, key, value):
        if key in self._operations:
            if self._operations[key] != value: raise ValueError('operation content conflict')
            return
        if len(self._operations) >= self.config['max_operations']: raise OperationCapacity('operation capacity')
        self._operations[key] = deepcopy(value)

    def _revoke_attempt(self, attempt):
        aid = attempt['attempt_id']
        if aid in self._aborted: return
        self._aborted.add(aid)
        self.journal.armed = False
        self._control('revoke', dict(binding=self.binding, simulated=self.config['simulated'], kind='revoke',
            operation_id=str(uuid.uuid4()), control_epoch=attempt['new_epoch'], stop_revision=attempt['stop_revision']))

    def _withdraw_rearms(self, *, send_revoke):
        for gid, item in list(self.pending.items()):
            if item['op'] != 'rearm': continue
            if send_revoke: self._revoke_attempt(item['params']['attempt'])
            else: self._aborted.add(item['params']['attempt']['attempt_id'])
            self._reply(item['peer'], item['rid'], False, error='gate_result_unknown')
            del self.pending[gid]
        self.journal.armed = False

    def _abort(self, reason):
        if self.failed: return
        self.failed = True
        self.ready = False
        self._withdraw_rearms(send_revoke=True)
        self._control('stop_unbound', {})
        for item in self.pending.values():
            self._reply(item['peer'], item['rid'], False, error='gate_result_unknown')
        self.pending.clear()
        self._startup = None
        self.reason = reason

    def _advance(self, now):
        if type(now) is not int or not 0 <= now < 2**64 or self._last_now is not None and now < self._last_now:
            self._abort('clock_rollback')
            return False
        self._last_now = now
        for gid, item in list(self.pending.items()):
            if now < item['deadline']: continue
            if item['op'] == 'rearm': self._revoke_attempt(item['params']['attempt'])
            self._reply(item['peer'], item['rid'], False, error='gate_result_unknown')
            del self.pending[gid]
        if self._last_tick is not None and now-self._last_tick>self.config['tick_timeout_ns']:
            self._abort('supervisor_tick_gap')
        if self.ready and (self._last_gate_seen is None or now-self._last_gate_seen>=self.config['gate_state_timeout_ns']):
            self._abort('gate_state_stale')
        if self.registry.failed:
            self._abort('source_restart_required')
        if self._startup is not None and now >= self._startup_deadline:
            self._abort('startup_result_unknown')
        return not self.failed

    def _start(self, now):
        roster = self.registry.description()['roster']
        b = dict(robot_id=self.journal.robot_id, resource=self.journal.resource, boot_id=self.journal.boot_id,
                 backend_instance=self.journal.backend_instance, graph_id=self.registry.graph_id,
                 gate_instance=roster[self.config['gate_source']], driver_instance=roster[self.config['driver_source']])
        self.binding = checked('Binding', b)
        self._startup_deadline = now + self.config['startup_timeout_ns']
        if self._startup_deadline >= 2**64: raise ValueError('startup deadline overflow')
        discover = dict(v=2, kind='discover', operation_id=str(uuid.uuid4()), simulated=self.config['simulated'],
                        valid_until_ns=str(self._startup_deadline), **{k:b[k] for k in ('robot_id', 'resource', 'boot_id', 'driver_instance')})
        self._startup = 'discover'
        self._startup_request = checked('DriverArm', discover)
        self._startup_last_emit = now
        self._emit('arm', discover)

    def tick(self, now_ns):
        if not self._advance(now_ns): return self._take()
        if self._last_tick is not None and now_ns - self._last_tick > self.config['tick_timeout_ns']:
            self._abort('supervisor_tick_gap')
            return self._take()
        self._last_tick = now_ns
        try:
            if not self.registry.ready: return self._take()
            if self.binding is None: self._start(now_ns)
            elif self.ready and self._gate_probe is None and now_ns-self._last_gate_seen>=max(1,self.config['gate_state_timeout_ns']//3):
                probe=self._control('state',{});self._gate_probe=(probe['id'],now_ns)
            elif self._startup and now_ns-self._startup_last_emit >= max(1,self.config['startup_timeout_ns']//4):
                self._emit('arm' if self._startup in ('discover','driver_bind') else 'execution_control', self._startup_request)
                self._startup_last_emit = now_ns
        except (ValueError, TypeError, KeyError, OverflowError): self._abort('invalid_startup')
        return self._take()

    def on_input_closed(self, port, now_ns):
        required={'tick','execution_reply','gate','chassis','pose','trust','goal_status','localization_reset_request'}
        required.update(peer['reply_port'] for peer in self.registry.peers.values())
        if port is None or port in required:
            return self.close(now_ns)
        self._advance(now_ns)
        return self._take()

    def close(self, now_ns):
        self._advance(now_ns)
        self._abort('input_closed')
        return self._take()

    def on_chassis(self, raw, now_ns):
        if not self._advance(now_ns): return self._take()
        try:
            kind = raw.get('kind') if isinstance(raw, dict) else None
            if kind == 'feedback':
                m = checked('DriverFeedback', raw)
                if not self._scope(m): raise ValueError('driver binding')
                return self._take()
            if self._startup == 'discover' and kind == 'discovery':
                m = checked('DriverDiscovery', raw)
                req = self._startup_request
                for key in ('operation_id', 'robot_id', 'resource', 'boot_id', 'driver_instance', 'simulated'):
                    if m[key] != req[key]: raise ValueError('discovery mismatch')
                # Startup is whole-graph only: a prebound/running driver needs a
                # negative withdrawal and a new graph, never an in-place takeover.
                if m['state'] != 'disarmed' or m['bind_nonce'] == 'consumed': raise ValueError('driver not unbound')
                deadline = min(uint64(m['valid_until_ns']), self._startup_deadline)
                if now_ns >= deadline: raise ValueError('expired nonce')
                request = dict(v=2, kind='bind_disarmed', binding=self.binding, simulated=self.config['simulated'],
                               operation_id=str(uuid.uuid4()), bind_nonce=m['bind_nonce'], valid_until_ns=str(deadline))
                self._startup = 'driver_bind'
                self._startup_request = checked('DriverArm', request)
                self._emit('arm', request)
            elif self._startup == 'driver_bind' and kind == 'bound':
                ack = checked('DriverBound', raw)
                req = self._startup_request
                if not self._scope(ack) or any(ack[k] != req[k] for k in ('operation_id','bind_nonce')) or now_ns >= uint64(req['valid_until_ns']):
                    raise ValueError('bind acknowledgement mismatch')
                self._startup = 'gate_bind'
                self._startup_request = self._control('bind', dict(request=req, ack=ack))
            elif kind in ('discovery','bound'):
                # Replayed old startup acks have no positive effect. An unknown
                # acknowledgement before binding is a startup protocol failure.
                if self._startup in ('discover','driver_bind'): raise ValueError('unsolicited startup acknowledgement')
            else: raise ValueError('invalid chassis message')
        except (ValueError, KeyError, TypeError, OverflowError): self._abort('invalid_driver_reply')
        return self._take()

    def _observe_gate(self, state):
        if not isinstance(state, dict) or not self._scope(state) or type(state.get('armed')) is not bool or type(state.get('bound')) is not bool:
            raise ValueError('gate state identity')
        if self.ready and not state['bound']:raise ValueError('gate binding lost')
        uint64(state['control_epoch']);uint64(state['fence_seq'])
        if type(state.get('restart_required')) is not bool or not isinstance(state.get('reason'),str):
            raise ValueError('gate state shape')
        if state.get('restart_required') is True: raise ValueError('gate restart required')
        self.journal.observe_gate_v2(state, self.binding)

    def on_gate_state(self, state, now_ns):
        if not self._advance(now_ns) or self.binding is None:return self._take()
        try:
            self._observe_gate(state)
            # Unsolicited/queued state is never a liveness renewal.
            if not state['armed'] and state.get('reason')!='pending_driver_arm':
                for item in list(self.pending.values()):
                    if item['op']=='rearm' and uint64(state['control_epoch'])>=uint64(item['params']['attempt']['new_epoch']):
                        self._withdraw_rearms(send_revoke=True)
                        break
        except (ValueError,KeyError,TypeError,OverflowError):self._abort('invalid_gate_state')
        return self._take()

    def on_gate_reply(self, raw, now_ns):
        if not self._advance(now_ns): return self._take()
        if not isinstance(raw, dict): return self._take()
        gid = raw.get('id')
        if self._gate_probe is not None and gid==self._gate_probe[0]:
            issued=self._gate_probe[1];self._gate_probe=None
            try:
                if raw.get('ok') is not True or raw.get('phase')!='final' or not issued<=now_ns<issued+self.config['gate_state_timeout_ns']:raise ValueError('probe deadline')
                self._observe_gate(raw['state'])
                self._last_gate_seen=max(self._last_gate_seen or 0,issued)
            except (ValueError,KeyError,TypeError):self._abort('invalid_gate_probe')
            return self._take()
        startup = self._startup in ('gate_bind','initial_revoke') and gid == self._startup_request['id']
        item = self.pending.get(gid)
        if not startup and item is None: return self._take()
        try:
            if type(raw['ok']) is not bool or raw['phase'] not in ('prepare','pending','final'):
                raise ValueError('gate response shape')
            self._observe_gate(raw['state'])
            if startup:
                if raw['phase'] == 'pending':
                    return self._take()
                if raw['phase'] != 'final' or not raw['ok']: raise ValueError('startup rejected')
                if self._startup == 'gate_bind':
                    if raw['state']['armed'] or not raw['state']['bound']: raise ValueError('binding armed')
                    epoch = max(1, uint64(raw['state']['control_epoch']))
                    fence = dict(binding=self.binding, simulated=self.config['simulated'], kind='revoke',
                                 operation_id=str(uuid.uuid4()), control_epoch=str(epoch), stop_revision='0')
                    self._startup = 'initial_revoke'
                    self._startup_request = self._control('revoke', fence)
                else:
                    ack = checked('FenceAck', raw['value'])
                    if ack['request'] != self._startup_request['params'] or uint64(ack['ack_at_ns']) > now_ns:
                        raise ValueError('initial fence mismatch')
                    self._initial_fence = ack
                    self._startup = None
                    self.ready = True
                    self._last_gate_seen=now_ns
                return self._take()
            if raw['phase'] == 'prepare':
                if item['op'] != 'rearm' or not raw['ok']: raise ValueError('unexpected prepare')
                arm = checked('DriverArm', raw['value'])
                a = item['params']['attempt']
                if (not self.ready or arm['kind'] != 'prepare_arm' or not self._scope(arm)
                    or arm['attempt'] != a or arm['fence_seq'] != item['params']['fence']['ack']['fence_seq']
                    or now_ns >= uint64(a['D_driver']) or a['attempt_id'] in self._aborted):
                    raise ValueError('prepare no longer authorized')
                if a['attempt_id'] not in self._prepared:
                    self._prepared.add(a['attempt_id'])
                    self._emit('arm', arm)
                return self._take()
            if raw['phase'] == 'pending' and item['op'] != 'state' and not (item['op']=='evidence' and not raw['ok'] and raw.get('error')=='STOP_PENDING'):
                return self._take()
            value = raw.get('value')
            if raw['ok'] and item['op'] in ('revoke','retire'):
                value = checked('FenceAck', value)
                if value['request'] != item['params'] or uint64(value['ack_at_ns']) > now_ns:
                    raise ValueError('fence acknowledgement mismatch')
            if raw['ok'] and item['op'] == 'rearm':
                a = item['params']['attempt']
                if (not isinstance(value,dict) or value.get('armed') is not True or value.get('control_epoch') != a['new_epoch']
                    or value.get('attempt_id') != a['attempt_id'] or not raw['state']['armed']):
                    raise ValueError('rearm final mismatch')
            if item['op']=='state' and 'attempt_id' in item['params']:
                value=dict(attempt_id=item['params']['attempt_id'],recorded=deepcopy(value),current=deepcopy(raw['state']),pending=raw['phase']=='pending')
            self._reply(item['peer'], item['rid'], raw['ok'], value, raw.get('error'))
            del self.pending[gid]
        except (ValueError, KeyError, TypeError, OverflowError):
            if startup: self._abort('invalid_gate_startup')
            elif item:
                if item['op'] == 'rearm': self._revoke_attempt(item['params']['attempt'])
                self._reply(item['peer'],item['rid'],False,error='gate_result_unknown')
                self.pending.pop(gid,None)
        return self._take()

    def receive(self, raw, peer, now_ns):
        healthy = self._advance(now_ns)
        rid = 'unknown'
        try:
            r = parse_message('NavRequest',raw).value
            rid = r['id']
            if not hmac.compare_digest(r['token'],self.config['token']) or type(r['params']) is not dict:
                raise ValueError('unauthorized request')
            op,p = r['op'],r['params']
            if op == 'describe' and not p:
                description = self.registry.description()
                value = dict(protocol=self.protocol,binding=deepcopy(self.binding),simulated=self.config['simulated'],
                    source_ready=self.registry.ready,ready=self.ready,restart_required=self.failed,
                    source_protocol='nav-source/1',manifest=deepcopy(self.registry.manifest),roster=description['roster'],
                    roster_sha256=description.get('roster_sha256'),control_epoch=str(self.journal.epoch),armed=self.journal.armed,
                    capabilities=['execution.feedback/2','execution.arm_ack/2','execution.command_fence/2','execution.mode/1'],
                    initial_fence=deepcopy(self._initial_fence),max_goals=self.journal.max_goals)
                if self.api_capabilities is not None:value['api_capabilities']=deepcopy(self.api_capabilities())
                self._reply(peer,rid,True,value)
                return self._take()
            if not healthy or not self.ready: raise ValueError('execution startup pending')
            if op == 'health':
                pulse = checked('HealthPulse',p)
                seq,issued,until = (uint64(pulse[k]) for k in ('sequence','issued_at_ns','valid_until_ns'))
                if not self._scope(pulse) or issued>now_ns or now_ns>=until or until-issued>self.config['health_max_ttl_ns']:
                    raise ValueError('health scope/deadline')
                if seq>self._health_sequence:
                    if self._last_tick is None or now_ns-self._last_tick>self.config['tick_timeout_ns']: raise ValueError('tick expired')
                    self._health_sequence,self._health_until=seq,until
                    self._control('health',pulse)
                self._reply(peer,rid,True)
                return self._take()
            if op == 'dispatch' and set(p)=={'goal'}:
                outputs,value=self.journal.dispatch(p['goal'],now_ns=now_ns)
                for port,payload in outputs:self._emit(port,payload)
                self._reply(peer,rid,True,self.journal.source_lookup(p['goal']['id']))
                return self._take()
            if op == 'lookup' and set(p)=={'goal_id'}:
                self._reply(peer,rid,True,self.journal.source_lookup(p['goal_id']))
                return self._take()
            if op == 'read_state' and not p:
                self._reply(peer,rid,True,self.journal.read_state())
                return self._take()
            if op == 'cancel' and set(p)=={'goal_id','backend_instance','control_epoch'}:
                for port,payload in self.journal.cancel(**p):self._emit(port,payload)
                self._reply(peer,rid,True,self.journal.lookup(p['goal_id']))
                return self._take()
            negative=op in ('revoke','retire')
            deadline=now_ns+self.config['relay_timeout_ns']
            if deadline>=2**64: raise ValueError('relay deadline overflow')
            if negative:
                p=checked('FenceRequest',p)
                if not self._scope(p) or p['kind']!=op: raise ValueError('fence scope')
                try:self._remember('fence:'+p['operation_id'],p)
                except OperationCapacity:
                    self._withdraw_rearms(send_revoke=False)
                    self._control(op,p)
                    self._reply(peer,rid,False,error='gate_result_unknown')
                    return self._take()
                if op=='retire':
                    try:self.journal.retire_v2(p)
                    except JournalCapacity:
                        self._abort('journal_capacity')
                        self._reply(peer,rid,False,error='gate_result_unknown')
                        return self._take()
                else:self._withdraw_rearms(send_revoke=False)
            elif op=='rearm':
                if set(p)!={'attempt','fence'}: raise ValueError('rearm shape')
                a=checked('RearmAttempt',p['attempt']);f=checked('FenceContext',p['fence'])
                if not self._scope(a) or not self._scope(f['ack']['request']) or a['attempt_id'] in self._aborted or now_ns>=uint64(a['D_driver']):raise ValueError('attempt unavailable')
                self._remember('arm:'+a['attempt_id'],p)
                deadline=min(deadline,uint64(a['D_relay']))
            elif op=='renew':
                c={k:v for k,v in p.items() if k not in ('sequence','valid_until_ns')}
                execution_identity(c);self.journal._scope(c)
                if len(p)!=11 or not uint64(p['sequence']) or now_ns>=uint64(p['valid_until_ns']):raise ValueError('lease shape/deadline')
            elif op=='evidence':
                f=checked('FenceContext',p)
                if not self._scope(f['ack']['request']):raise ValueError('evidence scope')
            elif op=='state':
                if p and (set(p)!={'attempt_id'} or not ident(p['attempt_id'])):raise ValueError('state selector')
            else:raise ValueError('unsupported operation')
            for item in self.pending.values():
                if item['peer']==peer and item['rid']==rid:
                    if item['op']!=op or item['params']!=p:raise ValueError('RPC content conflict')
                    return self._take()  # no deadline refresh or extra arm intent
            if len(self.pending)>=self.config['max_pending']:
                if negative:self._control(op,p)  # safety withdrawal still delivered, result unknown
                self._reply(peer,rid,False,error='gate_result_unknown' if negative else 'gate_capacity')
                return self._take()
            c=self._control(op,p)
            self.pending[c['id']]=dict(peer=peer,rid=rid,op=op,params=deepcopy(p),deadline=deadline)
        except (ValueError,TypeError,KeyError,OverflowError,RecursionError):
            self._reply(peer,rid,False,error='invalid, unauthorized or unavailable execution request')
        return self._take()
