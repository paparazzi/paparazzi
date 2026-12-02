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

(**
 * Add the messages of the modules used by the aircraft of a configuration
 * to the pprzlink messages (top level make), see sw/lib/ocaml/module_msgs.ml
 *)

let () =
  let base = ref None
  and conf = ref None
  and all = ref false
  and dir = ref Module_msgs.default_dir in
  let options = [
    "-base", Arg.String (fun x -> base := Some x), " pprzlink messages.xml (mandatory)";
    "-conf", Arg.String (fun x -> conf := Some x), " conf.xml with the aircraft (optional, no module messages without it)";
    "-all", Arg.Set all, " Messages of all the modules (to test the modules), instead of the ones of -conf";
    "-o", Arg.String (fun x -> dir := x), (Printf.sprintf " Output directory (default %s)" Module_msgs.default_dir)
  ] in
  Arg.parse options (fun _ -> ()) "Usage: gen_messages.out -base messages.xml [-conf conf.xml | -all] [-o dir]";
  let base = match !base with
    | None -> prerr_endline "gen_messages: -base is mandatory"; exit 1
    | Some b -> b in
  (* the modules loaded by the aircraft of the configuration, an aircraft that can't be parsed is skipped *)
  let all_modules = fun () ->
    List.concat (List.map (fun d ->
      List.filter_map (fun f ->
        if Filename.check_suffix f ".xml" then
          try
            let m = Module.from_file (Filename.concat d f) in
            if m.Module.messages <> None then Some m else None
          with _ -> None
        else None) (Array.to_list (try Sys.readdir d with _ -> [||]))) Env.modules_paths) in
  let modules = match !conf with
    | _ when !all -> all_modules ()
    | None -> []
    | Some c when not (Sys.file_exists c) -> Printf.eprintf "Warning: %s not found\n%!" c; []
    | Some c ->
      let conf_xml = ExtXml.parse_file c in
      List.concat (List.map (fun a ->
        try
          let ac = Aircraft.parse_aircraft ~parse_af:true ~parse_ap:true ~parse_fp:true ~verbose:false "" a in
          Module_msgs.aircraft_modules ac
        with e ->
          Printf.eprintf "Warning: module messages of aircraft %s not added (%s)\n%!"
            (ExtXml.attrib_or_default a "name" "?") (Printexc.to_string e);
          []
      ) (List.filter (fun x -> Xml.tag x = "aircraft") (Xml.children conf_xml))) in
  try
    let assigned = Module_msgs.generate ~dir:!dir base modules in
    Printf.printf "%d module message(s) added to the pprzlink messages\n%!" (List.length assigned)
  with Module_msgs.Error e ->
    Printf.eprintf "Module messages error: %s\n%!" e;
    exit 1
