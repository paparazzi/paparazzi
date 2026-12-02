(*
 * Copyright (C) 2026 Freek van Tienen
 *
 * This file is part of paparazzi.
 *
 * paparazzi is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2, or (at your option)
 * any later version.
 *
 * paparazzi is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with paparazzi; see the file COPYING.  If not, see
 * <http://www.gnu.org/licenses/>.
 *
 *)

(** Messages of the modules
 *
 * A module describes pprzlink messages in its XML (<messages><message class="telemetry|datalink" ...>).
 * They are added to the classes of the pprzlink messages.xml with an id from the free ones,
 * only for the modules used by the aircraft of the configuration:
 * - top level make: all the aircraft of conf.xml (gen_messages.out)
 * - aircraft build: the messages of the aircraft missing or changed are added or updated,
 *   the ids of the other messages are kept
 *
 * Files in var/build/messages:
 * - base.xml: the pprzlink messages without the module messages
 * - modules.xml: the module messages with their module and id
 * - messages.xml: base.xml with the module messages, installed as var/messages.xml
 *)

open Printf

let (//) = Filename.concat

exception Error of string
let error = fun fmt -> ksprintf (fun s -> raise (Error s)) fmt

let classes = [ "telemetry"; "datalink" ]
let max_id = 255

let default_dir = Env.paparazzi_home // "var" // "build" // "messages"
let base_file = fun dir -> dir // "base.xml"
let modules_file = fun dir -> dir // "modules.xml"
let messages_file = fun dir -> dir // "messages.xml"

(** A module message: its class, its module and the pprzlink message (without id) *)
type msg = { cls: string; name: string; module_name: string; xml: Xml.xml }

let key = fun m -> (m.cls, m.name)

(** Lowercase tags and attribute names (the DTD check of a module XML uppercases them)
 * and remove the empty texts, so a message is the same after being written and read back *)
let rec lower = function
  | Xml.PCData _ as x -> x
  | Xml.Element (t, a, c) ->
    let l = String.lowercase_ascii in
    let c = List.filter (function Xml.PCData s -> String.trim s <> "" | _ -> true) c in
    Xml.Element (l t, List.map (fun (n, v) -> (l n, v)) a, List.map lower c)

(** The pprzlink message node of a message of a module XML, without the class *)
let pprzlink_node = fun ?id xml ->
  let xml = lower xml in
  let attribs = List.filter (fun (a, _) -> a = "name" || a = "link") (Xml.attribs xml) in
  let attribs = match id with
    | None -> attribs
    | Some i -> List.filter (fun (a, _) -> a = "name") attribs @ [ "id", string_of_int i ]
                @ List.filter (fun (a, _) -> a = "link") attribs in
  Xml.Element ("message", attribs, Xml.children xml)

(** The messages of a module *)
let of_module = fun (m:Module.t) ->
  match m.Module.messages with
  | None -> []
  | Some xml ->
    List.map (fun x ->
      let name = try Xml.attrib x "name" with _ ->
        error "module %s: message without name" m.Module.name in
      let cls = ExtXml.attrib_or_default x "class" "telemetry" in
      if not (List.mem cls classes) then
        error "module %s: message %s: class '%s' should be one of %s"
          m.Module.name name cls (String.concat ", " classes);
      { cls; name; module_name = m.Module.name; xml = pprzlink_node x }
    ) (List.filter (fun x -> Xml.tag x = "message") (Xml.children xml))

(** The messages of a list of modules (each module once), sorted by class and name *)
let of_modules = fun (modules:Module.t list) ->
  let seen = Hashtbl.create 15 in
  let modules = List.filter (fun m ->
      if Hashtbl.mem seen m.Module.name then false
      else (Hashtbl.add seen m.Module.name (); true)) modules in
  let msgs = List.concat (List.map of_module modules) in
  let names = Hashtbl.create 15 in
  List.iter (fun m ->
    (* PPRZ_MSG_ID_<NAME> is the same for all the classes, the names must be unique *)
    try
      let other = Hashtbl.find names m.name in
      error "message %s is defined by the modules %s and %s" m.name other m.module_name
    with Not_found -> Hashtbl.add names m.name m.module_name
  ) msgs;
  List.sort (fun a b -> compare (key a) (key b)) msgs

(** The modules loaded for at least one target of an aircraft *)
let aircraft_modules = fun (ac:Aircraft.t) ->
  Hashtbl.fold (fun _ conf l ->
    List.fold_left (fun l (t, m) -> if t <> Aircraft.Unloaded then m :: l else l)
      l conf.Aircraft.modules
  ) ac.Aircraft.config_by_target []

(** Message class of a pprzlink messages.xml *)
let find_class = fun base cls ->
  try ExtXml.child base ~select:(fun x -> Xml.attrib x "name" = cls) "msg_class"
  with Not_found -> error "no class %s in the pprzlink messages" cls

(** Check the messages against the pprzlink messages (base) *)
let check_base = fun base msgs ->
  let names = Hashtbl.create 300 in
  List.iter (fun c ->
    List.iter (fun x -> Hashtbl.replace names (Xml.attrib x "name") (Xml.attrib c "name"))
      (Xml.children c)) (Xml.children base);
  List.iter (fun m ->
    try
      let c = Hashtbl.find names m.name in
      error "module %s: message %s is already a pprzlink message (%s class)" m.module_name m.name c
    with Not_found -> ()
  ) msgs

(** Assign the ids to the messages, keeping the id of the [previous] messages
 * (same class, name and module), the others get the lowest free id of their class *)
let assign_ids = fun ?(previous=[]) base msgs ->
  check_base base msgs;
  let used = Hashtbl.create 300 in
  List.iter (fun cls ->
    List.iter (fun x -> Hashtbl.replace used (cls, int_of_string (Xml.attrib x "id")) ())
      (Xml.children (find_class base cls))) classes;
  let kept = List.filter_map (fun m ->
      try
        let (p, id) = List.find (fun (p, _) -> key p = key m) previous in
        if p.module_name = m.module_name && not (Hashtbl.mem used (m.cls, id)) then begin
          Hashtbl.replace used (m.cls, id) ();
          Some (m, id)
        end else None
      with Not_found -> None) msgs in
  let rest = List.filter (fun m -> not (List.exists (fun (k, _) -> key k = key m) kept)) msgs in
  let assigned = List.map (fun m ->
      let rec free = fun i ->
        if i > max_id then
          error "no free id left in the %s class for the message %s of module %s" m.cls m.name m.module_name
        else if Hashtbl.mem used (m.cls, i) then free (i + 1)
        else i in
      let id = free 1 in
      Hashtbl.replace used (m.cls, id) ();
      (m, id)) rest in
  List.sort (fun (a, _) (b, _) -> compare (key a) (key b)) (kept @ assigned)

(** The pprzlink messages with the module messages added to their class *)
let merge = fun base assigned ->
  match base with
  | Xml.Element (tag, attribs, children) ->
    let children = List.map (fun c ->
        let cls = Xml.attrib c "name" in
        let added = List.filter_map (fun (m, id) ->
            if m.cls = cls then Some (pprzlink_node ~id m.xml) else None) assigned in
        match c with
        | Xml.Element (t, a, msgs) -> Xml.Element (t, a, msgs @ added)
        | x -> x
      ) children in
    Xml.Element (tag, attribs, children)
  | _ -> error "invalid pprzlink messages"

(** File with the module messages and their id *)
let to_xml = fun assigned ->
  Xml.Element ("module_messages", [],
    List.map (fun (m, id) ->
      match pprzlink_node ~id m.xml with
      | Xml.Element (_, a, c) -> Xml.Element ("message", ("class", m.cls) :: ("module", m.module_name) :: a, c)
      | x -> x) assigned)

let of_xml = fun xml ->
  List.map (fun x ->
    let m = { cls = Xml.attrib x "class"; name = Xml.attrib x "name";
              module_name = Xml.attrib x "module"; xml = pprzlink_node x } in
    (m, int_of_string (Xml.attrib x "id"))) (Xml.children xml)

(** Write [text] to [file] if it is different, returns true if written *)
let write_if_changed = fun file text ->
  let old = try
      let ic = open_in_bin file in
      let s = really_input_string ic (in_channel_length ic) in
      close_in ic; Some s
    with _ -> None in
  if old = Some text then false
  else begin
    let oc = open_out_bin file in
    output_string oc text;
    close_out oc;
    true
  end

let rec mkdir = fun d ->
  if not (Sys.file_exists d) then begin
    mkdir (Filename.dirname d);
    Sys.mkdir d 0o755
  end

let to_string = fun xml -> "<?xml version=\"1.0\"?>\n" ^ ExtXml.to_string_fmt xml ^ "\n"

(** Write the module messages and the merged messages of [dir], returns true if the merged messages changed *)
let write = fun dir base assigned ->
  ignore (write_if_changed (modules_file dir) (to_string (to_xml assigned)));
  write_if_changed (messages_file dir) (to_string (merge base assigned))

(** Top level: the module messages of [modules] added to the pprzlink messages [base_xml] *)
let generate = fun ?(dir=default_dir) base_xml modules ->
  mkdir dir;
  ignore (write_if_changed (base_file dir) (to_string (ExtXml.parse_file base_xml)));
  (* base.xml as read back, as by the aircraft build, so both write the same messages *)
  let base = ExtXml.parse_file (base_file dir) in
  let assigned = assign_ids base (of_modules modules) in
  ignore (write dir base assigned);
  assigned

(** Aircraft build: add or update the messages of [modules] in the files of [dir],
 * the other messages and their ids are kept, returns true if the messages changed *)
let update = fun ?(dir=default_dir) modules ->
  if not (Sys.file_exists (base_file dir) && Sys.file_exists (modules_file dir)) then
    error "%s not found, run 'make' in the paparazzi folder" (modules_file dir);
  let base = ExtXml.parse_file (base_file dir) in
  let previous = of_xml (ExtXml.parse_file (modules_file dir)) in
  let msgs = of_modules modules in
  let same = fun (m, _) ->
    List.exists (fun (p, _) -> key p = key m && p.module_name = m.module_name
                               && Xml.to_string p.xml = Xml.to_string m.xml) previous in
  let current = List.map (fun m -> (m, 0)) msgs in
  if List.for_all same current then false
  else begin
    (* the previous messages not redefined by the modules are kept, with their id *)
    let others = List.filter (fun (p, _) -> not (List.exists (fun m -> m.name = p.name) msgs)) previous in
    let all = List.sort (fun a b -> compare (key a) (key b)) (List.map fst others @ msgs) in
    let assigned = assign_ids ~previous base all in
    write dir base assigned
  end
