(*
 * Configurations archived by gen_aircraft in var/conf
 *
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
 * along with paparazzi; see the file COPYING.  If not, write to
 * the Free Software Foundation, 59 Temple Place - Suite 330,
 * Boston, MA 02111-1307, USA.
 *
 *)

(** Every build archives its expanded configuration (airframe, flight plan, settings, ...
 * and messages) as var/conf/<date>_<md5>_<aircraft>.conf.gz. With these the ground segment
 * can use the configuration an aircraft actually runs, given the MD5 of its ALIVE message. *)

let (//) = Filename.concat

let archive_dir = Env.paparazzi_home // "var" // "conf"

(** Folder where the configuration of an archived build is unpacked
 * (as a root folder with conf/ and var/, like var/replay) *)
let unpack_dir = fun md5 -> "var" // "archive" // md5

(** MD5 of an ALIVE message as an hexadecimal string, "" if not an array *)
let hex_of_md5sum = function
  | PprzLink.Array array ->
    String.concat "" (Array.to_list (Array.map (fun v -> Printf.sprintf "%02x" (PprzLink.int_of_value v)) array))
  | _ -> ""

(** True for an MD5 made only of zeros (no signature in the firmware) *)
let is_null = fun md5 ->
  Str.string_match (Str.regexp "^0*$") md5 0

(** The archive of a build: the most recent var/conf/<date>_<md5>_<ac_name>.conf.gz,
 * with any aircraft name if [ac_name] is not given *)
let find = fun ?ac_name md5 ->
  if is_null md5 then None else
  let files = try Array.to_list (Sys.readdir archive_dir) with Sys_error _ -> [] in
  let key = "_" ^ md5 ^ "_" in
  let matches = fun f ->
    Filename.check_suffix f ".conf.gz" &&
    match Str.bounded_split (Str.regexp_string key) f 2 with
    | [_date; rest] ->
      begin match ac_name with
        | None -> true
        | Some n -> rest = n ^ ".conf.gz"
      end
    | _ -> false in
  match List.sort (fun a b -> compare b a) (List.filter matches files) with
  | f :: _ -> Some (archive_dir // f)
  | [] -> None

(** Date of an archive, from its name: "YY_MM_DD__hh_mm_ss" *)
let date_of_file = fun file ->
  let f = Filename.basename file in
  try
    Scanf.sscanf f "%2d_%2d_%2d__%2d_%2d_%2d_"
      (fun y m d hh mm ss -> Printf.sprintf "20%02d-%02d-%02d %02d:%02d:%02d" y m d hh mm ss)
  with _ -> f

(** Parse an archive: a <configuration> with <conf> and <protocol> *)
let load = fun file ->
  let ic = Ocaml_tools.open_compress file in
  let xml = try Xml.parse_in ic with e -> ignore (Unix.close_process_in ic); raise e in
  ignore (Unix.close_process_in ic);
  xml

(** MD5 of the current build of an aircraft in var/aircrafts, "" if not built *)
let current_md5 = fun ac_name ->
  try
    let f = open_in (Env.paparazzi_home // "var" // "aircrafts" // ac_name // "conf" // "aircraft.md5") in
    let md5 = try input_line f with End_of_file -> "" in
    close_in f;
    String.trim md5
  with Sys_error _ -> ""

(** The archive to use for an aircraft running the build [live_md5]: only when
 * it is not the current build in var/ and an archive of it exists *)
let for_aircraft = fun ac_name live_md5 ->
  if is_null live_md5 || live_md5 = current_md5 ac_name then None
  else find ~ac_name live_md5
