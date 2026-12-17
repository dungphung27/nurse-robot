#!/usr/bin/env python3
"""Voice -> existing Qwen navigation agent -> Nav2 (Gazebo only).

Frontend uses a JSON-lines worker under system Python; audio venv never imports ROS.
No motion by default. Every goal requires a fresh voice confirmation bound to the spoken pending target.
"""
import argparse
import json
import os
from pathlib import Path
import queue
import re
import signal
import subprocess
import sys
import threading
import time
import unicodedata
import uuid

PREFIX = "NAV_IPC "
ACTIVE = {"SENDING", "ACTIVE", "CANCEL_REQUESTED"}
STOP_WORDS = {"dung lai", "dung robot", "huy nhiem vu", "huy di chuyen",
              "dung di chuyen", "khoan da", "dung lai ngay"}
YES_WORDS = {"dong y","dong y di","xac nhan","xac nhan di","bat dau","bat dau di"}
NO_WORDS = {"khong","khong dong y","khong xac nhan","khong di","thoi","huy","huy bo"}
STATUS_WORDS = {"robot dang o dau", "dang o dau", "den noi chua",
                "robot den noi chua", "con bao xa", "trang thai di chuyen",
                "nhiem vu den dau roi"}


def norm(s):
    s=unicodedata.normalize("NFD",s.casefold().replace("đ","d"))
    return " ".join(re.findall(r"[a-z0-9]+","".join(c for c in s if not unicodedata.combining(c))))


def is_stop(text):
    s=norm(text)
    for prefix in ("robot oi ","ro bot oi "):
        if s.startswith(prefix):
            s=s[len(prefix):]
            break
    return s in STOP_WORDS


def confirmation_target(text,memory,lookup=None):
    s=norm(text)
    if not s.startswith("xac nhan "):
        return None
    tail=s[len("xac nhan "):].strip()
    hits=lookup(memory,tail) if lookup is not None else memory.search_location(tail)
    if not hits:
        hits=[r for r in memory.list_locations() if norm(r["id"])==tail]
    return hits[0]["id"] if len(hits)==1 else None


def resolve_dialogue_choice(text,choices,memory,lookup):
    """Only exact aliases or an unambiguous ordinal in the announced list.
    A choice fills a slot; it never authorizes motion.
    """
    spoken=norm(text)
    for prefix in ("robot oi ","ro bot oi "):
        if spoken.startswith(prefix):
            spoken=spoken[len(prefix):].strip()
            break
    spoken=re.sub(r"^(?:toi chon|anh chon|minh chon|chon) ", "", spoken)
    # Do not strip "không", "đừng", conditional phrases or conjunctions.
    spoken=re.sub(r" (?:nhe|nha|a|giup toi)$", "", spoken)
    allowed={r["id"] for r in choices}
    ids={r["id"] for r in lookup(memory,spoken) if r["id"] in allowed}
    ordinals={"1":1,"mot":1,"nhat":1,"2":2,"hai":2,"3":3,"ba":3,
              "4":4,"bon":4,"tu":4,"5":5,"nam":5}
    ordinal=re.sub(r"^(?:cai |phuong an |lua chon )?(?:so |thu )?", "", spoken)
    index=ordinals.get(ordinal)
    if index is not None and 1<=index<=len(choices):
        ids.add(choices[index-1]["id"])
    return next(iter(ids)) if len(ids)==1 else None


def ipc(kind,**payload):
    print(PREFIX+json.dumps({"kind":kind,**payload},ensure_ascii=False,allow_nan=False),flush=True)


def worker_main():
    p=argparse.ArgumentParser()
    p.add_argument("--worker",action="store_true")
    p.add_argument("--workspace",required=True)
    p.add_argument("--agent-dir",required=True)
    p.add_argument("--model",required=True)
    p.add_argument("--execute",action="store_true")
    p.add_argument("--allow-unverified",action="store_true")
    p.add_argument("--timeout",type=float,default=300)
    a=p.parse_args()
    if not 0 < a.timeout < 3600:
        raise ValueError("timeout ngoài phạm vi.")
    if os.getenv("ROS_DOMAIN_ID")!="34" or os.getenv("ROS_LOCALHOST_ONLY")!="1":
        ipc("fatal",text="Cần ROS_DOMAIN_ID=34 và ROS_LOCALHOST_ONLY=1; chỉ chạy trong Gazebo.")
        return 2
    ws=Path(a.workspace).expanduser().resolve()
    agent_dir=Path(a.agent_dir).expanduser().resolve()
    sys.path[:0]=[str(ws/"tools"),str(agent_dir)]
    commands=queue.Queue()
    stop=threading.Event()
    def read_commands():
        try:
            for line in sys.stdin:
                if stop.is_set():
                    break
                try:
                    commands.put(json.loads(line))
                except ValueError:
                    continue
        finally:
            commands.put({"op":"shutdown","id":"eof"})
    def interrupt(_sig,_frame):
        commands.put({"op":"shutdown","id":"signal"})
    signal.signal(signal.SIGTERM,interrupt)
    signal.signal(signal.SIGINT,interrupt)
    skill=None
    ros_initialized=False
    pending=None
    clarification=None
    active=None
    fault=False
    logdir=None
    def reply(req,**data):
        ipc("reply",id=req,**data)
    try:
        import rclpy
        from rclpy.signals import SignalHandlerOptions
        from hospital_navigation_skill import SemanticMemory,validate_map,NavigationSkill
        from qwen_navigation_agent import Agent,read_robot_state,exact_location_matches,navigation_tail
        from qwen_agent_v32 import Ollama,base
        memory=SemanticMemory(ws/"maps/semantic/hospital_places.json")
        memory.require_valid()
        m=validate_map(memory,ws/"maps/rtabmap/hospital_final.yaml")
        import datetime
        logdir=agent_dir/"logs"/("voice_nav_"+datetime.datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
        logdir.mkdir(parents=True,exist_ok=False)
        trace=base.Trace(logdir/"trace.jsonl",verbose=False)
        rclpy.init(args=[],signal_handler_options=SignalHandlerOptions.NO)
        ros_initialized=True
        skill=NavigationSkill(memory,m)
        agent=Agent(memory,Ollama(a.model,256),lambda:read_robot_state(skill),trace)
        threading.Thread(target=read_commands,daemon=True).start()
        ipc("ready",execute=a.execute,log=str(logdir),locations=len(memory.locations))
        while True:
            skill.spin(0.05)
            now=time.monotonic()
            if pending and now>pending["expires"]:
                pending=None
            if clarification and now>clarification["expires"]:
                clarification=None
            if active is not None:
                status=skill.get_navigation_status()
                if status["status"] in ACTIVE and now>=active["deadline"] and not active.get("cancel_deadline"):
                    skill.cancel_navigation()
                    active["cancel_deadline"]=now+15
                if status["status"] in ACTIVE and active.get("cancel_deadline") and now>=active["cancel_deadline"]:
                    status={"status":"UNKNOWN","warning":"Chưa xác nhận hủy; kiểm tra RViz2."}
                    fault=True
                if status["status"] not in ACTIVE:
                    name=active["name"]
                    result=status["status"]
                    if result=="SUCCEEDED":
                        spoken=f"Dạ, Nav2 báo em đã đến {name}."
                    elif result=="CANCELED":
                        spoken="Dạ, Nav2 báo nhiệm vụ di chuyển đã được hủy."
                    elif result=="UNKNOWN":
                        fault=True
                        spoken="Chưa xác nhận được robot đã dừng hoặc đã đến đích. Anh kiểm tra R V I z."
                    else:
                        spoken=f"Dạ, em chưa đến được {name}. Anh kiểm tra điều hướng."
                    trace.record("NAVIGATION_RESULT",{"target":active["id"],"result":status})
                    ipc("result",status=status,text=spoken,location_id=active["id"])
                    active=None
            try:
                cmd=commands.get_nowait()
            except queue.Empty:
                continue
            if not isinstance(cmd,dict):
                continue
            op,req=cmd.get("op"),cmd.get("id")
            try:
                if op=="shutdown":
                    pending=None
                    clarification=None
                    if skill.get_navigation_status().get("status") in ACTIVE:
                        skill.cancel_navigation()
                        result=skill.wait(0)
                        reply(req,ok=result["status"] not in ACTIVE and result["status"]!="UNKNOWN",status=result)
                    else:
                        reply(req,ok=not fault,status=skill.get_navigation_status())
                    break
                if op=="discard":
                    pending=None
                    clarification=None
                    reply(req,ok=True)
                    continue
                if op=="cancel":
                    had_pending=pending is not None or clarification is not None
                    pending=None
                    clarification=None
                    if active is not None:
                        skill.cancel_navigation()
                        active["cancel_deadline"]=time.monotonic()+15
                        reply(req,ok=True,text="Dạ, em đã yêu cầu Nav2 hủy nhiệm vụ. Chờ xác nhận.")
                    elif fault:
                        reply(req,ok=False,text="Trạng thái goal chưa rõ. Anh kiểm tra R V I z.")
                    else:
                        reply(req,ok=True,text="Dạ, em đã bỏ đề xuất di chuyển." if had_pending else "Dạ, không có nhiệm vụ của phiên này đang chạy.")
                    continue
                if op=="status":
                    st=skill.get_navigation_status()
                    if active:
                        rem=st.get("distance_remaining_m")
                        text=f"Em đang thực hiện nhiệm vụ tới {active['name']}."
                        if rem is not None:
                            text+=f" Còn khoảng {rem:.1f} mét."
                    elif fault:
                        text="Trạng thái di chuyển chưa xác định. Anh kiểm tra R V I z."
                    else:
                        text="Hiện không có nhiệm vụ đang chạy trong phiên này."
                    reply(req,ok=True,text=text,status=st,active=bool(active))
                    continue
                if op=="confirm":
                    if fault or active or not pending:
                        reply(req,ok=False,text="Không có đề xuất còn hiệu lực để xác nhận.")
                        continue
                    text=cmd.get("text","")
                    if not isinstance(text,str) or cmd.get("token")!=pending["token"]:
                        pending=None
                        reply(req,ok=False,text="Đề xuất đã thay đổi. Anh hãy yêu cầu lại địa điểm.")
                        continue
                    spoken=norm(text)
                    if spoken in NO_WORDS:
                        pending=None
                        reply(req,ok=True,text="Dạ, em bỏ đề xuất di chuyển.")
                        continue
                    resolved=confirmation_target(text,memory,exact_location_matches)
                    positive=spoken in YES_WORDS or resolved==pending["id"]
                    if not positive:
                        # A repeated bare destination is not permission.
                        # A changed/unknown target invalidates the old proposal.
                        tail=navigation_tail(text)
                        candidate=tail if tail else spoken
                        matches=exact_location_matches(memory,candidate)
                        target_ids={r["id"] for r in matches}
                        target_like=bool(tail or re.match(r"^(?:phong|cau thang|thang bo|thang may|khu le tan)\b",spoken))
                        if (spoken.startswith("xac nhan ") or
                            (target_ids and target_ids!={pending["id"]}) or
                            (target_like and not target_ids) or
                            re.match(r"^khong (?:di|den|muon|can)\b",spoken)):
                            pending=None
                            reply(req,ok=False,text="Dạ, em đã bỏ đề xuất cũ. Anh hãy nói lại địa điểm muốn đến.")
                        else:
                            reply(req,ok=False,text=f"Dạ, em vẫn đang chờ xác nhận đi đến {pending['name']}. Anh chỉ cần nói đồng ý.",
                                  pending={k:pending[k] for k in ("token","id","name")})
                        continue
                    target=pending
                    pending=None
                    trace.record("VOICE_CONFIRMED",{"location_id":target["id"],"text":text})
                    skill.navigate_to_location(target["id"],execute=a.execute,allow_unverified=a.allow_unverified)
                    active={"id":target["id"],"name":target["name"],"deadline":time.monotonic()+a.timeout}
                    reply(req,ok=True,active=True,text=f"Dạ, em bắt đầu nhiệm vụ đi đến {target['name']}.")
                    continue
                if op not in ("analyze","clarify"):
                    reply(req,ok=False,text="Lệnh bridge không hợp lệ.")
                    continue
                if active or fault:
                    reply(req,ok=False,text="Robot đang có nhiệm vụ hoặc trạng thái chưa rõ. Không nhận goal mới.")
                    continue
                pending=None
                question=cmd.get("text")
                if not isinstance(question,str) or not question.strip():
                    reply(req,ok=False,text="Em chưa nghe rõ yêu cầu.")
                    continue
                chosen=None
                if op=="clarify":
                    if not clarification or cmd.get("token")!=clarification["token"]:
                        clarification=None
                        reply(req,ok=False,text="Dạ, câu hỏi trước đã hết hiệu lực. Anh nói lại nơi muốn đến.")
                        continue
                    spoken=norm(question)
                    if spoken in NO_WORDS:
                        clarification=None
                        reply(req,ok=True,text="Dạ, em bỏ yêu cầu di chuyển.")
                        continue
                    chosen=resolve_dialogue_choice(question,clarification["choices"],memory,exact_location_matches)
                    if chosen is None:
                        # A fresh complete request may replace the old one,
                        # but a bare unrelated target or "yes" cannot fill it.
                        tail=navigation_tail(question)
                        hits=exact_location_matches(memory,tail) if tail else []
                        if len(hits)==1:
                            trace.record("CLARIFICATION_REPLACED",{"old_request":clarification["request"],"new_request":question})
                            clarification=None
                        else:
                            reply(req,ok=False,text="Dạ, anh chọn "+" hay ".join(r["name"] for r in clarification["choices"])+"?",
                                  clarification={k:clarification[k] for k in ("token","choices")})
                            continue
                    else:
                        row=memory.resolve(chosen)
                        trace.record("CLARIFICATION_RESOLVED",{"original_request":clarification["request"],
                                     "user_reply":question,"selected_id":chosen})
                        # Complete the old intent with a verified slot, not
                        # a coordinate or an inferred motion permission.
                        question="Đi đến "+row["name"]
                        clarification=None
                else:
                    clarification=None
                parsed=agent.analyze(question)
                trace.record("VOICE_AGENT_DECISION",parsed)
                d=parsed["decision"]
                if d["kind"]!="MISSION":
                    # Only a deterministic navigation clarification with
                    # at least two actual semantic IDs opens this slot.
                    choices=d.get("choices",[])
                    if d["kind"]=="CLARIFY" and navigation_tail(question) and isinstance(choices,list):
                        valid=[]
                        seen=set()
                        for choice in choices:
                            if not isinstance(choice,dict) or not isinstance(choice.get("id"),str):
                                continue
                            ident=choice["id"]
                            if ident not in seen and ident in memory.locations:
                                r=memory.resolve(ident)
                                valid.append({"id":ident,"name":r["name"]})
                                seen.add(ident)
                        if 2<=len(valid)<=8:
                            clarification={"token":uuid.uuid4().hex,"choices":valid,
                                           "request":question,"expires":time.monotonic()+35}
                            trace.record("CLARIFICATION_OPEN",{"request":question,"choices":valid})
                            reply(req,ok=True,text=d["response_vi"],decision=d,
                                  clarification={k:clarification[k] for k in ("token","choices")})
                            continue
                    reply(req,ok=True,text=d["response_vi"],decision=d,
                          chat=(d["intent"]=="CONVERSATION" and d["kind"]=="ANSWER"))
                    continue
                ident=d["resolved"]["destination_id"]
                if chosen is not None and ident!=chosen:
                    reply(req,ok=False,text="Dạ, đích phân tích không khớp lựa chọn của anh. Chưa gửi goal.")
                    continue
                row=memory.resolve(ident)
                skill.plan_to_location(ident)
                planned=skill.wait(30)
                trace.record("PLAN_RESULT",planned)
                if planned["status"]!="SUCCEEDED":
                    reply(req,ok=False,text="Dạ, chưa tìm được đường đi hợp lệ.",decision=d,plan=planned)
                    if planned["status"]=="UNKNOWN":
                        fault=True
                    continue
                if not a.execute:
                    reply(req,ok=True,text=f"Dạ, đã tính đường đi tới {row['name']}. Đang ở chế độ xem trước, chưa di chuyển.",
                          decision=d,plan=planned)
                    continue
                if row.get("pose_verified") is not True and not a.allow_unverified:
                    reply(req,ok=False,text="Pose chưa được xác minh. Chỉ cho phép thử trong Gazebo với cờ thử nghiệm.")
                    continue
                pending={"token":uuid.uuid4().hex,"id":ident,"name":row["name"],
                         "expires":time.monotonic()+35}
                reply(req,ok=True,text=f"Dạ, em đã tìm được đường tới {row['name']}. Anh nói đồng ý để em đi.",
                      pending={k:pending[k] for k in ("token","id","name")},decision=d,plan=planned)
            except Exception as exc:
                trace.record("ERROR",{"operation":op,"message":str(exc)})
                # Fail closed even if a ROS request's outcome is uncertain.
                if skill.get_navigation_status().get("status") in ACTIVE and active is None:
                    skill.cancel_navigation()
                    result=skill.wait(0)
                    fault=result["status"]=="UNKNOWN"
                pending=None
                clarification=None
                reply(req,ok=False,text="Dạ, chưa thể thực hiện yêu cầu. Anh kiểm tra log.",error=str(exc))
    except Exception as exc:
        ipc("fatal",text=str(exc))
        return 2
    finally:
        stop.set()
        if skill:
            if skill.get_navigation_status().get("status") in ACTIVE:
                skill.cancel_navigation()
                result=skill.wait(0)
                if result["status"]=="UNKNOWN":
                    ipc("fatal",text="Không xác nhận được hủy goal; kiểm tra RViz2 ngay.")
            skill.node.destroy_node()
        if ros_initialized and rclpy.ok():
            rclpy.shutdown()
    return 0


class VoiceNavClient:
    """Audio process side; never imports ROS or launches shell commands."""
    def __init__(self,args):
        self.args=args
        cmd=[args.nav_python,str(Path(__file__).resolve()),"--worker","--workspace",args.nav_workspace,
             "--agent-dir",args.nav_agent_dir,"--model",args.model,"--timeout",str(args.nav_timeout)]
        if args.nav_execute:
            cmd.append("--execute")
        if args.nav_allow_unverified:
            cmd.append("--allow-unverified")
        self.responses=queue.Queue()
        self.events=queue.Queue()
        self.event_flag=threading.Event()
        self.ready=threading.Event()
        self.startup_error=None
        self.closing=False
        self.pending=None
        self.pending_kind=None
        self.active=False
        self.fault=False
        self.proc=subprocess.Popen(cmd,stdin=subprocess.PIPE,stdout=subprocess.PIPE,
                                   text=True,encoding="utf-8",bufsize=1,start_new_session=True)
        self.thread=threading.Thread(target=self._reader,daemon=True)
        self.thread.start()
        if not self.ready.wait(35) or self.startup_error:
            error=self.startup_error or "ROS worker chưa khởi động."
            self.close()
            raise RuntimeError(error)

    def _reader(self):
        try:
            for line in self.proc.stdout:
                if not line.startswith(PREFIX):
                    print("[ROS]",line.rstrip(),flush=True)
                    continue
                msg=json.loads(line[len(PREFIX):])
                kind=msg.get("kind")
                if kind=="ready":
                    print("[NAV READY]",msg,flush=True)
                    self.ready.set()
                elif kind=="reply":
                    self.responses.put(msg)
                elif kind in ("result","fatal"):
                    if kind=="fatal":
                        self.startup_error=msg.get("text")
                        self.ready.set()
                    self.events.put(msg)
                    self.event_flag.set()
        finally:
            if not self.closing:
                self.startup_error=self.startup_error or "ROS worker đã thoát."
                self.events.put({"kind":"fatal","text":self.startup_error})
                self.event_flag.set()
                self.responses.put({"kind":"fatal","text":self.startup_error})
            self.ready.set()

    def rpc(self,op,timeout=420,**payload):
        if self.proc.poll() is not None:
            raise RuntimeError("ROS worker không còn chạy.")
        ident=uuid.uuid4().hex
        self.proc.stdin.write(json.dumps({"op":op,"id":ident,**payload},ensure_ascii=False)+"\n")
        self.proc.stdin.flush()
        deadline=time.monotonic()+timeout
        while True:
            left=deadline-time.monotonic()
            if left<=0:
                raise RuntimeError("ROS worker timeout; không xác nhận trạng thái goal.")
            try:
                msg=self.responses.get(timeout=min(left,1))
            except queue.Empty:
                if self.proc.poll() is not None:
                    raise RuntimeError("ROS worker đã thoát.")
                continue
            if msg.get("kind")=="fatal":
                raise RuntimeError(msg["text"])
            if msg.get("id")==ident:
                print("[NAV]",json.dumps(msg,ensure_ascii=False),flush=True)
                return msg

    def discard(self):
        self.pending=None
        self.pending_kind=None
        if self.proc.poll() is None and not self.active:
            self.rpc("discard",timeout=10)

    def drain_events(self):
        out=[]
        self.event_flag.clear()
        while True:
            try:
                msg=self.events.get_nowait()
            except queue.Empty:
                break
            self.active=False
            self.pending=None
            self.pending_kind=None
            if msg["kind"]=="fatal" or msg.get("status",{}).get("status")=="UNKNOWN":
                self.fault=True
            print("[NAV EVENT]",json.dumps(msg,ensure_ascii=False),flush=True)
            out.append(msg.get("text","Chưa xác định trạng thái robot."))
        return out

    def handle(self,text):
        if self.fault:
            return {"text":"Trạng thái điều hướng chưa rõ. Anh kiểm tra R V I z trước khi tiếp tục."}
        if is_stop(text):
            self.pending=None
            self.pending_kind=None
            return self.rpc("cancel",timeout=20)
        if norm(text) in STATUS_WORDS and self.active:
            return self.rpc("status",timeout=10)
        if self.active:
            return {"text":"Em đang di chuyển. Anh có thể nói robot ơi, dừng lại hoặc hỏi còn bao xa."}
        if self.pending:
            # Every subsequent recognized utterance stays in the confirmation
            # dialogue until approval, denial, expiry, or a changed destination.
            # Never let a failed confirmation reset intent via Qwen.
            token=self.pending["token"]
            op="clarify" if self.pending_kind=="clarify" else "confirm"
            self.pending=None
            self.pending_kind=None
            res=self.rpc(op,timeout=420 if op=="clarify" else 35,text=text,token=token)
        elif norm(text) in YES_WORDS or norm(text).startswith("xac nhan "):
            return {"text":"Dạ, chưa có nhiệm vụ nào cần xác nhận."}
        else:
            res=self.rpc("analyze",text=text)
        self.pending=res.get("pending") or res.get("clarification")
        self.pending_kind="clarify" if res.get("clarification") else "confirm" if res.get("pending") else None
        self.active=bool(res.get("active"))
        return res

    def close(self):
        self.closing=True
        if self.proc.poll() is None:
            try:
                res=self.rpc("shutdown",timeout=25)
                if not res.get("ok"):
                    print("[NAV WARNING] Chưa xác nhận goal đã hủy; kiểm tra RViz2.",flush=True)
            except Exception as exc:
                print("[NAV WARNING] Shutdown:",exc,"Kiểm tra RViz2.",flush=True)
            try:
                self.proc.stdin.close()
            except Exception:
                pass
            try:
                self.proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self.proc.terminate()
                try:
                    self.proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    self.proc.kill()
                    self.proc.wait()
        self.thread.join(timeout=2)
        for pipe in (self.proc.stdin,self.proc.stdout):
            if pipe is not None and not pipe.closed:
                pipe.close()


if __name__=="__main__":
    sys.exit(worker_main())
