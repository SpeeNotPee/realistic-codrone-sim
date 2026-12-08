"""shared helpers for the hw_spike tests: a scripted ui and a quick way to run against the fake."""

import hw_spike


class ScriptedUI:
    """stands in for the console. prompts return at once; on_prompt lets a test act on them"""

    interactive = True
    tick_s = 1.0

    def __init__(self, on_prompt=None, answers=None, timed=False):
        self.lines = []
        self.on_prompt = on_prompt
        self.answers = list(answers or [])
        self.timed = timed
        self.asked = []

    def say(self, text=""):
        self.lines.append(text)
        if self.on_prompt:
            self.on_prompt(text)

    def status(self, text):
        self.lines.append(text)

    def ask(self, text):
        if self.timed:
            raise AssertionError("timed mode asked for input: %r" % text)
        self.asked.append(text)
        self.say(text)
        return self.answers.pop(0) if self.answers else ""

    def enter_pressed(self):
        return False

    def clear(self):
        pass

    def text(self):
        return "\n".join(self.lines)


def quick_config(**overrides):
    """small counts so a full run stays fast on the virtual clock"""
    cfg = hw_spike.Config(steps=hw_spike.STEP_ORDER[:5], count=40, info_count=5, sweep_count=30,
                          give_up=20, listen_s=3.0)
    for key, value in overrides.items():
        setattr(cfg, key, value)
    return cfg


def run_fake(fake, cfg=None, ui=None):
    """run the spike against a fake. returns (exit code, report, ui)"""
    cfg = cfg or quick_config()
    ui = ui or ScriptedUI()
    report = hw_spike.new_report(cfg, "test", [])
    code = hw_spike.run(fake, cfg, ui, report, clock=fake.now, sleep=fake.sleep)
    return code, report, ui


def mode_commands(fake):
    """(time, option) of every ModeController command the fake took in"""
    return [(g[0], g[4][1]) for g in fake.commands_seen() if g[4][0] == 0x0A and not g[5]]
