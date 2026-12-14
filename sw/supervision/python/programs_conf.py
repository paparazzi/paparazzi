# Copyright (C) 2008-2022 The Paparazzi Team
# released under GNU GPLv2 or later. See COPYING file.
from __future__ import annotations
from dataclasses import dataclass, field
from typing import List, Optional, Tuple, Dict
from lxml import etree as ET
from conf import *
from copy import deepcopy
import shlex


@dataclass
class Arg:
    flag: str
    constant: Optional[str]

    @staticmethod
    def parse(xml_arg):
        flag = xml_arg.get("flag")
        constant = xml_arg.get("constant")
        return Arg(flag, constant)

    def resolved(self, ac: Optional[Aircraft] = None) -> Arg:
        """Copy of this Arg, with @AIRCRAFT and @AC_ID replaced by the aircraft name and id."""
        constant = self.constant
        if constant is not None:
            if "@AIRCRAFT" in constant:
                constant = constant.replace("@AIRCRAFT", ac.name)
            if "@AC_ID" in constant:
                constant = constant.replace("@AC_ID", str(ac.ac_id))
        return Arg(self.flag, constant)

    def args(self, ac: Optional[Aircraft] = None) -> List[str]:
        arg = self.resolved(ac)
        output = [arg.flag] if arg.flag is not None else []
        if arg.constant is not None:
            output.append(arg.constant)
        return output

    def to_xml(self) -> ET.Element:
        xml = ET.Element("arg")
        if self.flag is not None:
            xml.set("flag", self.flag)
        if self.constant is not None:
            xml.set("constant", self.constant)
        return xml


@dataclass
class Program:
    name: str
    args: List[Arg] = field(default_factory=list)
    # full command line, as edited by the user. If set, it replaces the tool command and args.
    command_line: Optional[str] = None

    @staticmethod
    def parse(xml_program):
        name = xml_program.get("name")
        args = [Arg.parse(xml_arg) for xml_arg in xml_program.findall("arg")]
        command_line = xml_program.get("command_line")
        return Program(name, args, command_line)

    def resolved(self, ac: Optional[Aircraft] = None) -> Program:
        """Copy of this Program, with @AIRCRAFT and @AC_ID replaced in its args."""
        return Program(self.name, [arg.resolved(ac) for arg in self.args], self.command_line)

    @staticmethod
    def from_tool(t: Tool):
        return Program(t.name, deepcopy(t.args))

    @staticmethod
    def from_command_line(t: Tool, command_line: str) -> Program:
        """
        Program from a command line edited by the user.
        If it still starts with the tool executable, only the arguments are kept (no absolute path saved),
        else the whole command line is kept as is.
        """
        exe = t.executable()
        if t.shell:
            # raw shell text: keep everything after the executable as a single argument
            if command_line == exe:
                return Program(t.name, [])
            if command_line.startswith(exe + " "):
                return Program(t.name, [Arg(None, command_line[len(exe) + 1:])])
        else:
            try:
                tokens = shlex.split(command_line)
            except ValueError:
                tokens = []
            if len(tokens) > 0 and tokens[0] == exe:
                args = []
                for token in tokens[1:]:
                    last = args[-1] if len(args) > 0 else None
                    if last is not None and last.flag is not None and last.constant is None \
                            and not token.startswith("-"):
                        last.constant = token       # value of the previous flag
                    elif token.startswith("-"):
                        args.append(Arg(token, None))   # flag
                    else:
                        args.append(Arg(None, token))   # positional argument
                return Program(t.name, args)
        return Program(t.name, command_line=command_line)

    def to_xml(self) -> ET.Element:
        xml: ET._Element = ET.Element("program")
        xml.set("name", self.name)
        if self.command_line is not None:
            xml.set("command_line", self.command_line)
        else:
            for arg in self.args:
                xml.append(arg.to_xml())
        return xml


@dataclass
class Session:
    name: str
    programs: List[Program] = field(default_factory=list)

    @staticmethod
    def parse(xml_session):
        name = xml_session.get("name")
        programs = [Program.parse(xml_program) for xml_program in xml_session.findall("program")]
        return Session(name, programs)

    def to_xml(self) -> ET.Element:
        xml = ET.Element("session")
        xml.set("name", self.name)
        for p in self.programs:
            xml.append(p.to_xml())
        return xml


@dataclass
class Tool:
    name: str
    command: str
    icon: Optional[str]
    args: List[Arg]
    favorite: bool
    # run the command line by the shell
    shell: bool = False

    def executable(self) -> str:
        if self.command.startswith("$"):
            return self.command[1:]
        return os.path.join(utils.PAPARAZZI_SRC, self.command)

    @staticmethod
    def parse(xml_program) -> Tuple[str, Tool]:
        name = xml_program.get("name")
        command = xml_program.get("command")
        icon = xml_program.get("icon")
        if icon is None:
            icon = "default_tool_icon.svg"
        favorite = True if xml_program.get("favorite") is not None else False
        shell = xml_program.get("shell", "false").lower() == "true"
        args = [Arg.parse(xml_arg) for xml_arg in xml_program.findall("arg")]
        return name, Tool(name, command, icon, args, favorite, shell)


def parse_tools(cp) -> Dict[str, Tool]:
    tools = {}
    tools_dir = os.path.join(utils.CONF_DIR, "tools")
    for file in os.listdir(tools_dir):
        if file.endswith(".xml"):
            path = os.path.join(utils.CONF_DIR, "tools", file)
            xml = ET.parse(path).getroot()
            if xml.tag == "program":
                name, tool = Tool.parse(xml)
                tools[name] = tool
            else:
                print("unexpected tag ", xml.tag)

    # programs from control_panel.xml
    # override programs from conf/tools/*.xml
    control_panel = ET.parse(os.path.join(utils.CONF_DIR, cp))
    for xml_section in control_panel.getroot().findall("section"):
        if xml_section.get("name") == "programs":
            for xml_program in xml_section.findall("program"):
                name, tool = Tool.parse(xml_program)
                tools[name] = tool

    return tools


def parse_sessions(cp) -> List[Session]:
    control_panel = ET.parse(os.path.join(utils.CONF_DIR, cp))
    for xml_section in control_panel.getroot().findall("section"):
        if xml_section.get("name") == "sessions":
            return [Session.parse(xml_session) for xml_session in xml_section.findall("session")]
