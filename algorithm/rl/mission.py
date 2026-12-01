"""Offline mission contract. Mirrors Race_ParseTask/RaceTaskPlan; never drives hardware."""
from dataclasses import dataclass
from enum import Enum


class Skill(str, Enum):
    NAVIGATE = "navigate"
    ALIGN = "align"
    PICK = "pick"
    PLACE = "place"
    STACK = "stack"


@dataclass(frozen=True)
class Task:
    kind: str
    batch: int
    item: int = 0
    color: int = 0
    slot: int = 0

    @property
    def skills(self):
        if self.kind.startswith("go_") or self.kind == "return_start":
            return (Skill.NAVIGATE,)
        if self.kind in ("pick", "retrieve_rough"):
            return (Skill.ALIGN, Skill.PICK)
        return (Skill.ALIGN, Skill.STACK if self.kind == "stack_storage" else Skill.PLACE)


@dataclass(frozen=True)
class Request:
    run_id: str
    step: int
    skill_index: int
    task: Task
    skill: Skill
    schema: str = "car-skill-offline-v1"


@dataclass(frozen=True)
class Feedback:
    request: Request
    status: str
    confirmed: bool = False
    reason: str = ""
    source: str = "SIM_MOCK"


def build_plan(code):
    groups = code.split("+")
    if len(groups) != 4 or any(len(g) != 3 for g in groups):
        raise ValueError("expected AAA+PPP+BBB+QQQ")
    for i, g in enumerate(groups):
        allowed = "123" if i % 2 else "123456"
        if len(set(g)) != 3 or any(c not in allowed for c in g):
            raise ValueError("invalid QR group")
    if set(groups[0]) != set(groups[2]):
        raise ValueError("batch colors differ")
    colors = [tuple(map(int, groups[i])) for i in (0, 2)]
    slots = [tuple(map(int, groups[i])) for i in (1, 3)]
    tasks = []
    for b in (0, 1):
        if b:
            tasks.append(Task("go_material", b))
        for i, c in enumerate(colors[b]):
            tasks.append(Task("pick", b, i, c))
        tasks.append(Task("go_rough", b))
        for kind in ("place_rough", "retrieve_rough"):
            for i, c in enumerate(colors[b]):
                tasks.append(Task(kind, b, i, c, slots[b][i]))
        tasks.append(Task("go_storage", b))
        for i, c in enumerate(colors[b]):
            slot = slots[b][i] if b == 0 else slots[0][colors[0].index(c)]
            tasks.append(Task("place_storage" if b == 0 else "stack_storage", b, i, c, slot))
    tasks.append(Task("return_start", 1))
    return tuple(tasks)


class Mission:
    """Post-QR offline coordinator; caller must supply confirmed QR and mock feedback."""
    def __init__(self, run_id, code):
        if not isinstance(run_id, str) or not run_id:
            raise ValueError("unique run_id required")
        self.run_id = run_id
        self.tasks = build_plan(code)
        self.step = self.skill_index = 0
        self.state = "running"
        self.reason = ""

    def current(self):
        if self.state != "running":
            return None
        task = self.tasks[self.step]
        return Request(self.run_id, self.step, self.skill_index, task, task.skills[self.skill_index])

    def stop(self, reason):
        if self.state == "running":
            self.state, self.reason = "failed", reason

    def submit(self, feedback):
        request = self.current()
        if request is None:
            return False
        if feedback.source != "SIM_MOCK" or feedback.request != request:
            self.stop("invalid_source_or_request")
            return False
        if feedback.status == "running" and not feedback.confirmed:
            return True
        if feedback.status != "succeeded" or feedback.confirmed is not True:
            self.stop(feedback.reason or "unconfirmed_or_failed")
            return False
        self.skill_index += 1
        if self.skill_index == len(request.task.skills):
            self.step += 1
            self.skill_index = 0
            if self.step == len(self.tasks):
                self.state = "succeeded"
        return True
