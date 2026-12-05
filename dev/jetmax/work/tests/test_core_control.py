"""Independent geometry, sign, boundary and lifecycle regression checks.

Frozen before formal run: numeric absolute tolerance 1e-10; arm/TCP 1e-10 m;
wall-clock timeout/cancel ceilings .25 s under an offline substitute. These
ceilings test software boundedness, never physical stop response.
"""
import builtins
import math
from pathlib import Path
import random
import struct
import subprocess
import sys
import threading
import time
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"python"))
from jetmax_core import (ArmGeometry,ArmLimits,JetMaxKinematics,UnreachableError,
    ArmController,ArmWriteError,
    MecanumGeometry,MecanumKinematics,MecanumController,BaseLimits,
    GripperGeometry,PwmCalibration,ServoClient,MemoryServoTransport,FrameParser,
    ServoTimeout,ServoCancelled,ProtocolError,encode_frame,decode_frame)
from jetmax_core.servo import MOVE_STOP,ID_READ,POSITION_READ,VIN_LIMIT_READ

NUMERIC_TOLERANCE = 1e-10
DEADLINE_CEILING_S = .25


class VectorCase(unittest.TestCase):
    def assertVector(self,a,b,tol=NUMERIC_TOLERANCE):
        self.assertEqual(len(a),len(b))
        for actual,expected in zip(a,b):
            self.assertAlmostEqual(actual,expected,delta=tol)


class CoreMecanumTests(VectorCase):
    def setUp(self):
        self.k=MecanumKinematics()

    def test_independent_basis_and_opposites(self):
        r=.0965/2
        for twist,expected in [((.1,0,0),(.1/r,)*4),
            ((0,.1,0),(-.1/r,.1/r,.1/r,-.1/r)),
            ((0,0,.5),(-.1/r,.1/r,-.1/r,.1/r)),
            ((0,0,0),(0,0,0,0))]:
            self.assertVector(self.k.inverse(*twist),expected)
            self.assertVector(self.k.inverse(*[-v for v in twist]),tuple(-v for v in expected))
            self.assertVector(self.k.forward(expected),twist)

    def test_independent_combined_wheel_vector(self):
        # vx=.10,vy=.02,wz=.30 -> rim speeds .02,.18,.06,.14 m/s.
        self.assertVector(self.k.inverse(.1,.02,.3),tuple(v/.04825 for v in (.02,.18,.06,.14)))

    def test_seeded_roundtrip(self):
        rng=random.Random(619)
        for _ in range(200):
            twist=(rng.uniform(-.2,.2),rng.uniform(-.2,.2),rng.uniform(-.7,.7))
            self.assertVector(self.k.forward(self.k.inverse(*twist)),twist)

    def test_legacy_channels_sign_and_unit_golden(self):
        # At .1 m/s each rim has 100 mm/s; old formula yields 25 pulses/tick.
        self.assertEqual(self.k.to_legacy_pulses(self.k.inverse(.1,0,0)),(-25,25,25,-25))
        self.assertEqual(self.k.to_legacy_pulses(self.k.inverse(0,.1,0)),(-25,-25,-25,-25))
        self.assertEqual(self.k.to_legacy_pulses(self.k.inverse(0,0,.5)),(-25,25,-25,25))
        step=2*math.pi/(7832*.01)
        self.assertVector(self.k.from_legacy_pulses((-1,2,3,-4)),(3*step,step,4*step,2*step))

    def test_legacy_polar_conversion(self):
        self.assertVector(self.k.legacy_polar_to_twist(100,90,180),(.1,0,math.pi))
        self.assertVector(self.k.legacy_polar_to_twist(100,0,0),(0,-.1,0))
        for angle in (0,30,90,180,270,359):
            twist=self.k.legacy_polar_to_twist(100,angle,-30)
            self.assertVector(self.k.twist_to_legacy_polar(*twist),(100,angle,-30))

    def test_strict_limits_nonfinite_and_shape(self):
        for bad in (float("nan"),float("inf"),float("-inf"),True,"1"):
            with self.assertRaises(ValueError):self.k.inverse(bad,0,0)
        with self.assertRaises(ValueError):self.k.forward((1,2,3))
        with self.assertRaises(ValueError):self.k.checked_inverse(.300001,0,0)
        with self.assertRaises(ValueError):self.k.checked_inverse(.22,.22,0)
        with self.assertRaises(ValueError):self.k.checked_inverse(0,0,.800001)
        self.k.checked_inverse(.3,0,0)
        with self.assertRaises(ValueError):self.k.to_legacy_pulses((1000,)*4)
        with self.assertRaises(ValueError):self.k.from_legacy_pulses((0,0,0,128))
        with self.assertRaises(ValueError):MecanumGeometry(wheel_diameter=0)

    def test_reset_and_cache_match_quantized_sent_values(self):
        class Sink:
            def __init__(self):self.writes=[]
            def write_speeds(self,values):self.writes.append(values)
        sink=Sink();controller=MecanumController(sink)
        command=controller.command(.1,.03,.1)
        self.assertEqual(command.sent_pulses,sink.writes[-1])
        self.assertEqual(command.state_source,"command_cache_not_feedback")
        self.assertEqual(command.effective_wheels,self.k.from_legacy_pulses(sink.writes[-1]))
        self.assertNotEqual(command.effective_wheels,self.k.inverse(.1,.03,.1))
        controller.reset_motors()
        self.assertEqual(sink.writes[-1],(0,0,0,0))
        self.assertEqual(controller.last_command.requested_twist,(0,0,0))
        before=len(sink.writes)
        with self.assertRaises(ValueError):controller.command(float("nan"),0,0)
        self.assertEqual(len(sink.writes),before)

    def test_transport_failure_does_not_publish_new_cache(self):
        class Failing:
            def write_speeds(self,values):raise OSError("substitute failure")
        controller=MecanumController(Failing())
        with self.assertRaises(OSError):controller.command(.1,0,0)
        self.assertIsNone(controller.last_command)


class CoreArmTests(VectorCase):
    def setUp(self):self.k=JetMaxKinematics()

    def test_independent_home_and_yaw_axes(self):
        self.assertVector(self.k.forward((0,0,0)),(.16294,0,.2128))
        self.assertVector(self.k.forward((math.pi/2,0,0)),(0,.16294,.2128))
        self.assertVector(self.k.forward((-math.pi/2,0,0)),(0,-.16294,.2128))

    def test_independent_link_signs_and_thirty_degree_geometry(self):
        # Upper vector at +30deg: (+L2/2,0,sqrt(3)*L2/2).
        self.assertVector(self.k.forward((0,math.pi/6,0)),
            (.00814+.0642+.138+.0168,0,.0844+.1284*math.sqrt(3)/2))
        # Forearm at +30deg: (+sqrt(3)*L3/2,0,-L3/2).
        self.assertVector(self.k.forward((0,0,math.pi/6)),
            (.00814+.138*math.sqrt(3)/2+.0168,0,.0844+.1284-.069))

    def test_tcp_reference_and_composite_are_distinct(self):
        public=JetMaxKinematics(ArmGeometry(tcp_radial=0))
        composite=JetMaxKinematics(ArmGeometry(tcp_down=.095))
        self.assertVector(public.forward((0,0,0)),(.14614,0,.2128))
        self.assertVector(composite.forward((0,0,0)),(.16294,0,.1178))
        self.assertVector(self.k.to_legacy_position(self.k.forward((0,0,0))),(0,-162.94,212.8))

    def test_independent_ik_cardinal_and_vertical_target(self):
        self.assertVector(self.k.inverse((.16294,0,.2128)),(0,0,0))
        self.assertVector(self.k.inverse((0,.16294,.2128)),(math.pi/2,0,0))
        # The planar radial component is zero here; old atan(z/r) divided by zero.
        q=self.k.inverse((.02494,0,.0748))
        self.assertVector(self.k.forward(q),(.02494,0,.0748))

    def test_joint_limit_exact_edges(self):
        for i in range(3):
            for bound in (self.k.limits.lower[i],self.k.limits.upper[i]):
                q=[0,0,0];q[i]=bound
                self.k.forward(q)
                q[i]=bound+(-1e-8 if bound==self.k.limits.lower[i] else 1e-8)
                with self.assertRaises(ValueError):self.k.forward(q)

    def test_outer_inner_reach_and_yaw_sector(self):
        for point in ((.5,0,.1),(.02494,0,.0844),(-.16294,0,.2128),(0,0,.1)):
            with self.assertRaises(UnreachableError):self.k.inverse(point)
        for bad in (float("nan"),float("inf"),True):
            with self.assertRaises(ValueError):self.k.inverse((bad,0,.2))
        with self.assertRaises(ValueError):self.k.forward((0,0))

    def test_reach_annulus_boundaries_with_wide_limits(self):
        wide=ArmLimits((-math.pi,)*3,(math.pi,)*3)
        k=JetMaxKinematics(limits=wide)
        outer=.1284+.138;inner=.138-.1284
        for radius in (outer,inner):
            point=(.02494+radius,0,.0844)
            self.assertVector(k.forward(k.inverse(point)),point)
        with self.assertRaises(UnreachableError):k.inverse((.02494+outer+1e-8,0,.0844))
        with self.assertRaises(UnreachableError):k.inverse((.02494+inner-1e-8,0,.0844))

    def test_seeded_inverse_roundtrip_in_supported_working_sector(self):
        rng=random.Random(274)
        for _ in range(200):
            q=(rng.uniform(-1.8,1.8),rng.uniform(-.4,.7),rng.uniform(0,1.0))
            target=self.k.forward(q)
            self.assertVector(self.k.inverse(target,seed=q),q)

    def test_legacy_actuator_units_and_pulse_mapping(self):
        self.assertVector(self.k.to_legacy_angles((0,0,0)),(120,90,0))
        self.assertVector(self.k.joints_to_pulses((0,0,0)),(500,500,500))
        self.assertVector(self.k.pulses_to_joints((500,700,470)),(0,math.radians(-48),math.radians(-7.2)))
        for q in ((.3,.2,.1),(-.5,.6,.8)):
            self.assertVector(self.k.pulses_to_joints(self.k.joints_to_pulses(q)),q)
        position=(.1,-.03,.2)
        self.assertVector(self.k.from_legacy_position(self.k.to_legacy_position(position)),position)
        with self.assertRaises(ValueError):self.k.pulses_to_joints((500,500,1001))

    def test_coupled_coordinates_cancel_link_pitch(self):
        q=(.2,.3,.7);values=self.k.coupled_joints(q)
        self.assertEqual(values["arm_shoulder"]+values["shoulder_level"],0)
        self.assertEqual(values["arm_elbow"]+values["forearm_level"],0)
        self.assertEqual(values["arm_base"],.2)


class CoreGripperTests(VectorCase):
    def setUp(self):self.g=GripperGeometry()

    def test_independent_contact_edge_geometry(self):
        # Calculate each finger's inner edge from its pivot and rotating crank.
        theta0=math.asin((.0072-.00494)/.028999)
        for q in (0,.2,.4,.8):
            right_inner=.00494+.028999*math.sin(q+theta0)-.0072
            self.assertAlmostEqual(self.g.joint_to_width(q),2*right_inner,delta=1e-12)
        self.assertEqual(self.g.joint_to_width(0),0)
        self.assertGreater(self.g.max_width,.04)
        self.assertLess(self.g.max_width,.041)

    def test_roundtrip_monotonic_and_exact_boundaries(self):
        last=-1
        for i in range(101):
            q=.8*i/100;width=self.g.joint_to_width(q)
            self.assertGreater(width,last);last=width
            self.assertAlmostEqual(self.g.width_to_joint(width),q,delta=1e-12)
        self.assertEqual(self.g.width_to_joint(self.g.max_width),.8)
        for value in (-1e-10,self.g.max_width+1e-10,float("nan"),float("inf"),True):
            with self.assertRaises(ValueError):self.g.width_to_joint(value)
        for value in (-.1,.800001):
            with self.assertRaises(ValueError):self.g.joint_to_width(value)

    def test_pad_depth_is_not_assumed_fixed_tcp(self):
        self.assertAlmostEqual(self.g.pad_center_down(0),.046019+.028999*math.cos(self.g.closed_angle)+.025)
        self.assertNotEqual(self.g.pad_center_down(0),self.g.tcp_down)
        self.assertLess(self.g.pad_center_down(.8),self.g.pad_center_down(0))

    def test_explicit_pwm_direction_and_invalid_geometry(self):
        for endpoints in ((70,0),(0,70)):
            calibration=PwmCalibration(*endpoints)
            self.assertEqual(calibration.width_to_pwm_deg(0,self.g),endpoints[0])
            self.assertEqual(calibration.width_to_pwm_deg(self.g.max_width,self.g),endpoints[1])
        with self.assertRaises(ValueError):GripperGeometry(link_length=0)
        with self.assertRaises(ValueError):GripperGeometry(max_joint=2)
        with self.assertRaises(ValueError):PwmCalibration(20,20)


class CoreServoTests(VectorCase):
    def test_independent_fixed_stop_and_move_packets(self):
        self.assertEqual(encode_frame(3,MOVE_STOP),bytes.fromhex("55 55 03 03 0c ed"))
        self.assertEqual(encode_frame(1,1,struct.pack("<HH",500,1000)),
                         bytes.fromhex("55 55 01 07 01 f4 01 e8 03 16"))
        self.assertEqual(decode_frame(bytes.fromhex("55 55 02 04 0e 02 e9")).payload,b"\x02")

    def test_bad_checksum_length_and_id_rejected(self):
        for packet in (b"",b"UU\x01",bytes.fromhex("55 55 03 03 0c ee"),
                       bytes.fromhex("55 55 00 03 0c f0"),bytes.fromhex("55 55 03 04 0c ed")):
            with self.assertRaises(ProtocolError):decode_frame(packet)
        for servo_id in (0,255,-1,True):
            with self.assertRaises(ValueError):encode_frame(servo_id,12)

    def test_stream_noise_split_and_bad_frame_resynchronization(self):
        frame=encode_frame(2,ID_READ,b"\x02")
        parser=FrameParser()
        self.assertEqual(parser.feed(b"noise"+frame[:3]),())
        self.assertEqual(parser.feed(frame[3:]),(decode_frame(frame),))
        corrupt=bytearray(frame);corrupt[-1]^=1
        replies=parser.feed(bytes(corrupt)+frame)
        self.assertEqual(replies,(decode_frame(frame),))
        self.assertEqual(parser.rejected_frames,1)
        self.assertLessEqual(len(parser.buffer),70)

    def test_truncated_prefix_recovers_later_valid_reply(self):
        parser=FrameParser();frame=encode_frame(2,ID_READ,b"\x02")
        self.assertEqual(parser.feed(b"UU\x01\x30\x17"+frame),(decode_frame(frame),))

    def test_directed_id_and_stop_use_requested_id(self):
        def respond(packet):
            frame=decode_frame(packet)
            return encode_frame(frame.servo_id,ID_READ,bytes((frame.servo_id,))) if frame.command==ID_READ else b""
        transport=MemoryServoTransport(respond);client=ServoClient(transport)
        self.assertEqual(client.read_id(3),3)
        self.assertEqual(decode_frame(transport.writes[-1]).servo_id,3)
        client.stop(2)
        self.assertEqual(transport.writes[-1],bytes.fromhex("55 55 02 03 0c ee"))

    def test_wrong_id_command_and_payload_are_not_feedback(self):
        def respond(packet):
            return (encode_frame(2,POSITION_READ,struct.pack("<h",123)),
                    encode_frame(1,ID_READ,b"\x01"),
                    encode_frame(1,POSITION_READ,b"\x01"),
                    encode_frame(1,POSITION_READ,struct.pack("<h",456)))
        client=ServoClient(MemoryServoTransport(respond))
        self.assertEqual(client.read_position(1),456)
        self.assertEqual(client.command_cache,{})

    def test_no_reply_and_bad_reply_have_bounded_deadline(self):
        for response in (None,lambda _:b"UU\x01",lambda _:encode_frame(2,VIN_LIMIT_READ,b"1234")):
            client=ServoClient(MemoryServoTransport(response))
            start=time.monotonic()
            with self.assertRaises(ServoTimeout):client.read_vin_limit(1,timeout=.025)
            elapsed=time.monotonic()-start
            self.assertGreaterEqual(elapsed,.02)
            self.assertLess(elapsed,DEADLINE_CEILING_S)

    def test_vin_limit_reply_unsigned_and_id_payload_validation(self):
        transport=MemoryServoTransport(lambda _:encode_frame(3,VIN_LIMIT_READ,struct.pack("<HH",4500,12000)))
        self.assertEqual(ServoClient(transport).read_vin_limit(3),(4500,12000))
        bad=MemoryServoTransport(lambda _:encode_frame(3,ID_READ,b"\x02"))
        with self.assertRaises(ProtocolError):ServoClient(bad).read_id(3)

    def test_cache_records_only_sent_clamped_target(self):
        transport=MemoryServoTransport();client=ServoClient(transport)
        with self.assertRaises(ValueError):client.set_position(3,400,.1)
        self.assertEqual(transport.writes,[])
        target=client.set_position(3,400,.001,clamp=True)
        self.assertEqual((target.requested_pulse,target.sent_pulse,target.sent_duration_ms),(400,470,10))
        self.assertTrue(target.limited)
        self.assertEqual(struct.unpack("<HH",decode_frame(transport.writes[-1]).payload),(470,10))
        self.assertEqual(client.command_cache[3],target)
        self.assertEqual(target.state_source,"command_cache_not_feedback")
        client.stop(3);self.assertNotIn(3,client.command_cache)

    def test_invalid_commands_have_zero_writes(self):
        transport=MemoryServoTransport();client=ServoClient(transport)
        for args in ((0,500,.1),(4,500,.1),(1,float("nan"),.1),(1,500,float("inf")),(2,701,.1),(3,469,.1),(1,500,.009)):
            with self.assertRaises(ValueError):client.set_position(*args)
        self.assertEqual(transport.writes,[])
        self.assertEqual(client.command_cache,{})

    def test_transport_write_failure_does_not_update_cache(self):
        class Failing(MemoryServoTransport):
            def write(self,packet,timeout):raise OSError("substitute failure")
        client=ServoClient(Failing())
        with self.assertRaises(OSError):client.set_position(1,500,.1)
        self.assertEqual(client.command_cache,{})

    def test_external_cancel_interrupts_read_without_awaiting_deadline(self):
        event=threading.Event();transport=MemoryServoTransport();client=ServoClient(transport)
        errors=[]
        def read():
            try:client.read_position(1,timeout=1,cancel=event)
            except Exception as error:errors.append(error)
        thread=threading.Thread(target=read);thread.start()
        self._await_write(transport)
        start=time.monotonic();event.set();thread.join(DEADLINE_CEILING_S)
        self.assertFalse(thread.is_alive())
        self.assertLess(time.monotonic()-start,DEADLINE_CEILING_S)
        self.assertIsInstance(errors[0],ServoCancelled)

    def test_stop_bypasses_pending_read_and_invalidates_late_result(self):
        transport=MemoryServoTransport();client=ServoClient(transport);errors=[]
        def read():
            try:client.read_position(1,timeout=1)
            except Exception as error:errors.append(error)
        thread=threading.Thread(target=read);thread.start();self._await_write(transport)
        start=time.monotonic();client.cancel((1,2,3));thread.join(DEADLINE_CEILING_S)
        self.assertFalse(thread.is_alive())
        self.assertLess(time.monotonic()-start,DEADLINE_CEILING_S)
        self.assertIsInstance(errors[0],ServoCancelled)
        self.assertEqual([decode_frame(p).servo_id for p in transport.writes[-3:]],[1,2,3])
        self.assertTrue(all(decode_frame(p).command==MOVE_STOP for p in transport.writes[-3:]))
        before=len(transport.writes)
        with self.assertRaises(ServoCancelled):client.set_position(1,500,.1)
        self.assertEqual(len(transport.writes),before)
        transport.inject(encode_frame(1,POSITION_READ,struct.pack("<h",789)))
        client.reset_cancel()
        with self.assertRaises(ServoTimeout):client.read_position(1,timeout=.02)

    def test_late_transport_completion_never_becomes_valid_state(self):
        class LateRead(MemoryServoTransport):
            def read(self,size,timeout):
                time.sleep(.015)
                return encode_frame(1,POSITION_READ,struct.pack("<h",500))
        with self.assertRaises(ServoTimeout):ServoClient(LateRead()).read_position(1,timeout=.005)
        class LateWrite(MemoryServoTransport):
            def write(self,packet,timeout):
                time.sleep(.015)
                super().write(packet,timeout)
        client=ServoClient(LateWrite())
        with self.assertRaises(ServoTimeout):client.set_position(1,500,.1,timeout=.005)
        self.assertEqual(client.command_cache,{})

    def test_final_write_generation_check_rejects_stale_motion(self):
        transport=MemoryServoTransport();client=ServoClient(transport)
        generation=client._generation
        client.stop(1)
        with self.assertRaises(ServoCancelled):
            client._write(encode_frame(1,1,struct.pack("<HH",500,100)),time.monotonic()+.1,generation=generation)
        self.assertEqual(len(transport.writes),1)
        self.assertEqual(decode_frame(transport.writes[0]).command,MOVE_STOP)

    def test_concurrent_reads_serialize_and_do_not_cross_ids(self):
        def respond(packet):
            frame=decode_frame(packet)
            return encode_frame(frame.servo_id,POSITION_READ,struct.pack("<h",frame.servo_id*100))
        client=ServoClient(MemoryServoTransport(respond));answers={};errors=[]
        def read(i):
            try:answers[i]=client.read_position(i)
            except Exception as error:errors.append(error)
        threads=[threading.Thread(target=read,args=(i,)) for i in (1,2,3)]
        for thread in threads:thread.start()
        for thread in threads:thread.join(.25)
        self.assertFalse(errors);self.assertEqual(answers,{1:100,2:200,3:300})

    def _await_write(self,transport):
        deadline=time.monotonic()+.25
        while not transport.writes and time.monotonic()<deadline:time.sleep(.001)
        self.assertTrue(transport.writes)


class CoreArmCommandTests(VectorCase):
    def test_effective_cache_matches_sent_pulses_not_requested_target(self):
        transport=MemoryServoTransport();servo=ServoClient(transport);arm=ArmController(servo)
        requested=(.123,.222,.345)
        command=arm.set_joints(requested,.1)
        sent=tuple(struct.unpack("<HH",decode_frame(p).payload)[0] for p in transport.writes)
        self.assertEqual(command.sent_pulses,sent)
        self.assertEqual(command.effective_joints,arm.kinematics.pulses_to_joints(sent))
        self.assertEqual(command.effective_position,arm.kinematics.forward(command.effective_joints))
        self.assertNotEqual(command.effective_joints,requested)
        self.assertEqual(command.state_source,"command_cache_not_feedback")
        servo.stop(2)
        self.assertIsNone(arm.command_cache)

    def test_all_axis_limits_checked_before_first_write(self):
        transport=MemoryServoTransport();arm=ArmController(ServoClient(transport))
        with self.assertRaises(ValueError):arm.set_joints((0,0,-1),.1)
        self.assertEqual(transport.writes,[])
        self.assertIsNone(arm.command_cache)
        arm.set_joints((0,0,0),.1)
        previous=arm.command_cache
        with self.assertRaises(ValueError):arm.set_position((1,0,0),.1)
        self.assertIs(arm.command_cache,previous)
        self.assertEqual(len(transport.writes),3)

    def test_quantized_effective_target_must_remain_in_operational_limits(self):
        limits=ArmLimits((-1,-.5,-.1),(1,1.2,1.35))
        transport=MemoryServoTransport();arm=ArmController(ServoClient(transport),JetMaxKinematics(limits=limits))
        with self.assertRaisesRegex(ValueError,"quantized"):
            arm.set_joints((0,1.2,0),.1)
        self.assertEqual(transport.writes,[])

    def test_partial_write_failure_stops_all_and_invalidates_cache(self):
        class Partial(MemoryServoTransport):
            def write(self,packet,timeout):
                frame=decode_frame(packet)
                if frame.command==1 and frame.servo_id==2:raise OSError("second axis rejected")
                super().write(packet,timeout)
        transport=Partial();arm=ArmController(ServoClient(transport))
        with self.assertRaises(ArmWriteError) as context:arm.set_joints((0,0,0),.1)
        self.assertIsNone(context.exception.stop_error)
        self.assertIsNone(arm.command_cache)
        frames=[decode_frame(p) for p in transport.writes]
        self.assertEqual([(f.servo_id,f.command) for f in frames],[(1,1),(1,12),(2,12),(3,12)])

    def test_partial_failure_preserves_stop_failure_detail(self):
        class Failing(MemoryServoTransport):
            def write(self,packet,timeout):raise OSError("link unavailable")
        arm=ArmController(ServoClient(Failing()))
        with self.assertRaises(ArmWriteError) as context:arm.set_joints((0,0,0),.1)
        self.assertIn("ServoTimeout",context.exception.stop_error)
        self.assertIsNone(arm.command_cache)

    def test_cancel_during_first_write_prevents_remaining_motion(self):
        entered=threading.Event();release=threading.Event()
        class Slow(MemoryServoTransport):
            def write(self,packet,timeout):
                if decode_frame(packet).command==1:
                    entered.set()
                    if not release.wait(timeout):raise TimeoutError("substitute deadline")
                super().write(packet,timeout)
        transport=Slow();arm=ArmController(ServoClient(transport));errors=[]
        def move():
            try:arm.set_joints((0,0,0),.1,timeout=.2)
            except Exception as exc:errors.append(exc)
        moving=threading.Thread(target=move);moving.start();self.assertTrue(entered.wait(.2))
        cancelling=threading.Thread(target=lambda:arm.cancel(timeout=.2));cancelling.start()
        deadline=time.monotonic()+.2
        while not arm.servo_client.cancelled and time.monotonic()<deadline:time.sleep(.001)
        self.assertTrue(arm.servo_client.cancelled)
        release.set();moving.join(.25);cancelling.join(.25)
        self.assertFalse(moving.is_alive());self.assertFalse(cancelling.is_alive())
        self.assertIsInstance(errors[0],ArmWriteError)
        self.assertEqual(sum(decode_frame(p).command==1 for p in transport.writes),1)
        self.assertIsNone(arm.command_cache)


class CoreImportTests(unittest.TestCase):
    def test_import_and_construction_do_not_load_hardware_or_start_threads(self):
        code="""
import builtins,sys,threading
sys.path.insert(0,sys.argv[1])
original=builtins.__import__
def guarded(name,*args,**kwargs):
    if name.split('.')[0] in {'hiwonder','smbus','smbus2','serial','Jetson','rospy','justkinematics'}:
        raise AssertionError('hardware import: '+name)
    return original(name,*args,**kwargs)
builtins.__import__=guarded
def reject(*args,**kwargs):raise AssertionError('unexpected thread start')
threading.Thread.start=reject
import jetmax_core
jetmax_core.JetMaxKinematics()
jetmax_core.MecanumKinematics()
jetmax_core.GripperGeometry()
jetmax_core.ServoClient(jetmax_core.MemoryServoTransport())
print('hardware-free')
"""
        result=subprocess.run([sys.executable,"-B","-c",code,str(Path(__file__).resolve().parents[1]/"python")],
                              capture_output=True,text=True,timeout=5)
        self.assertEqual(result.returncode,0,result.stderr)
        self.assertEqual(result.stdout.strip(),"hardware-free")


if __name__ == "__main__":unittest.main()
