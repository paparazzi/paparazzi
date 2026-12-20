(*
 * Multi aircrafts receiver, logger and broadcaster
 *
 * Copyright (C) 2004 CENA/ENAC, Pascal Brisset, Antoine Drouin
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

let my_id = "ground"
let gps_mode_3D = 3
let no_md5_check = ref false
let replay_old_log = ref false
let wind_info = ref false
let log_name_arg = ref ""
let udp_json_stream_addr = ref "127.0.0.1"
let udp_json_stream_port = ref 9870
let udp_json_stream_disable = ref false

open Printf
open Latlong
open Server_globals
open Aircraft_server
open Quaternion
(*open Intruder*)
module U = Unix
module LL = Latlong

module Ground = struct let name = "ground" end
module Ground_Pprz = PprzLink.Messages(Ground)
module Tm_Pprz = PprzLink.Messages (struct let name = "telemetry" end)
module Dl_Pprz = PprzLink.Messages (struct let name = "datalink" end)

let dl_id = "ground_dl" (* Hack, should be [my_id] *)

let (//) = Filename.concat
let logs_path = Env.paparazzi_home // "var" // "logs"
let conf_xml = ExtXml.parse_file (Env.paparazzi_home // "conf" // "conf.xml")

let get_indexed_value = fun ?(text="UNK") t i ->
  if i >= 0 then t.(i) else text

(* enable aircraft traffic info messages by default *)
let ac_info = ref true

(** The aircrafts store *)
let aircrafts = Hashtbl.create 3

(** Broadcast of the received aircrafts *)
let aircraft_msg_period = 500 (* ms *)
let aircraft_msg_slow_period = 2000 (* ms *)
let wind_msg_period = 5000 (* ms *)
let send_aircrafts_msg = fun _asker _values ->
  assert(_values = []);
  let names = String.concat "," (Hashtbl.fold (fun k _v r -> k::r) aircrafts []) ^ "," in
  ["ac_list", PprzLink.String names]


let expand_aicraft x =
  let ac_name = ExtXml.attrib x "name" in
  let handle_error_message = fun error_type msg ->
    prerr_endline ("A failure occurred while processing aircraft '"^ac_name^"'");
    prerr_endline (" - "^error_type^" : "^msg);
    prerr_endline (" - '"^ac_name^"' will be ignored by the server");
    prerr_endline " - Please remove it from 'conf.xml' or fix its parameter(s)";
    flush stderr;
    Xml.Element ("ignoring_aircraft",["name", ac_name],[])
  in
  try
    (* parse aircraft *)
    let ac = Aircraft.parse_aircraft ~parse_all:true "" x in
    (* Add latest generated settings if any with a special tag as it is the only way to have this information.
     * The settings parsed by Aircraft module will not include module settings as we don't know the target.
     * It should be the correct settings, unless an aircraft is rebuilt with different parameters or target
     * and with the server already running and not restarted. *)
    let settings_xml = try
        let xml = ExtXml.parse_file (Env.paparazzi_home // "var" // "aircrafts" // ac_name // "settings.xml") in
        [Xml.Element ("generated_settings", [], Xml.children xml)]
      with _ -> []
    in
    
    (* expand procedures in flight plan and replace in aircraft conf *)
    let fp_file = Env.paparazzi_home // "conf" // ExtXml.attrib x "flight_plan" in
    let fp_xml = ExtXml.parse_file fp_file in
    let dir = Filename.dirname fp_file in
    let fp_xml = Fp_proc.process_includes dir fp_xml in
    let ac_xml = List.map (fun e -> match Xml.tag e with "flight_plan" -> fp_xml | _ -> e) ac.Aircraft.xml in

    if List.length ac.Aircraft.xml > 0 then Xml.Element (Xml.tag x, Xml.attribs x, ac_xml @ settings_xml)
    else failwith "Nothing to parse"
  with
    | Failure msg -> handle_error_message "Fail with" msg
    | Xml.File_not_found file -> handle_error_message "File not found" file
    | Module.Module_not_found m -> handle_error_message "Module not found" m
    | Dtd.Prove_error err -> handle_error_message "Dtd error" (Dtd.prove_error err)
    | Not_found -> handle_error_message "Not found" "sorry, something went wrong somewhere"
    | _ as e -> handle_error_message "Error" (Printexc.to_string e)

let make_element = fun t a c -> Xml.Element (t,a,c)

(** Archived configurations (var/conf) used by A/C that run another build than the one in var/:
 * A/C name -> (<conf> of the archive, <protocol> of the archive) *)
let archived_confs = Hashtbl.create 3

(** An aircraft of conf.xml expanded from its archived configuration, as [expand_aicraft] does,
 * with the messages of its build (a log has the messages of var/ for the other A/C) *)
let expand_archived_aircraft = fun x (conf, protocol) ->
  let fp_dir = Filename.dirname (Env.paparazzi_conf // ExtXml.attrib x "flight_plan") in
  let children = List.map (fun e ->
      match Xml.tag e with
      | "flight_plan" -> Fp_proc.process_includes fp_dir e
      | _ -> e) (Xml.children conf) in
  let settings = try [Xml.Element ("generated_settings", [], Xml.children (ExtXml.child conf "settings"))] with _ -> [] in
  Xml.Element (Xml.tag x, Xml.attribs x, children @ settings @ [protocol])

let log_xml = fun timeofday data_file ->
  let conf_children =
    List.map
      (fun x ->
        if Xml.tag x <> "aircraft" then x
        else try expand_archived_aircraft x (Hashtbl.find archived_confs (ExtXml.attrib x "name"))
        with Not_found -> expand_aicraft x)
      (Xml.children conf_xml) in
  let expanded_conf = make_element (Xml.tag conf_xml) (Xml.attribs conf_xml) conf_children in
  make_element
    "configuration"
    ["time_of_day", string_of_float timeofday; "data_file", data_file]
    [expanded_conf; PprzLink.messages_xml ()]


let start_time = U.gettimeofday ()

(* Name of the log header, the build version and the name of the data file *)
let log_header = ref None

(* Opens the log files *)
let logger = fun () ->
  let d = U.localtime start_time in
  let basename = sprintf "%02d_%02d_%02d__%02d_%02d_%02d" (d.U.tm_year mod 100) (d.U.tm_mon+1) (d.U.tm_mday) (d.U.tm_hour) (d.U.tm_min) (d.U.tm_sec) in
  if not (Sys.file_exists logs_path) then begin
    printf "Creating '%s'\n" logs_path; flush stdout;
    Unix.mkdir logs_path 0o755
  end;
  let log_name = if (!log_name_arg = "") then sprintf "%s.log" basename else sprintf "%s__%s.log" !log_name_arg basename in
  let data_name = if (!log_name_arg = "") then sprintf "%s.data" basename else sprintf "%s__%s.log" !log_name_arg basename in 
  let f = open_out (logs_path // log_name) in
  (* version string with whitespace/newline at the end stripped *)
  output_string f ("<!-- logged with runtime paparazzi_version " ^  Env.get_paparazzi_version () ^ " -->\n");
  let build_str =
    try
      let f = open_in (Env.paparazzi_home ^ "/var/build_version.txt") in
      let s = try input_line f with _ -> "UNKNOWN" in
      close_in f;
      s
    with _ -> "UNKNOWN" in
  output_string f ("<!-- logged with build paparazzi_version " ^ build_str ^ " -->\n");
  output_string f (Xml.to_string_fmt (log_xml start_time data_name));
  close_out f;
  log_header := Some (logs_path // log_name, build_str, data_name);
  open_out (logs_path // data_name)

(** Write the header of the log again, e.g. after an archived configuration is used *)
let rewrite_log_header = fun () ->
  match !log_header with
  | None -> ()
  | Some (file, build_str, data_name) ->
    let f = open_out file in
    output_string f ("<!-- logged with runtime paparazzi_version " ^  Env.get_paparazzi_version () ^ " -->\n");
    output_string f ("<!-- logged with build paparazzi_version " ^ build_str ^ " -->\n");
    output_string f (Xml.to_string_fmt (log_xml start_time data_name));
    close_out f

let time_of_timestamp = function
  | Some x -> x
  | None -> U.gettimeofday() -. start_time

let log = fun ?timestamp logging ac_name msg_name values ->
  match logging with
      Some log ->
        let s = string_of_values values in
        let t = time_of_timestamp timestamp in
        fprintf log "%.3f %s %s %s\n" t ac_name msg_name s; flush log
    | None -> ()


(* Socket configuration for streaming *)
let udp_fd = Unix.socket Unix.PF_INET Unix.SOCK_DGRAM 0
let udp_sockaddr = Unix.ADDR_INET (Unix.inet_addr_of_string !udp_json_stream_addr, !udp_json_stream_port)

(** Reboot detection: an A/C rebooted with the same build (cpu_time went back),
 * or started a new log file. GCSs are told with AIRCRAFT_REBOOT, to reset e.g.
 * the checklist. *)
type reboot_state = {
  mutable cpu_time : int option;      (* last cpu_time (ROTORCRAFT_STATUS, ROVER_STATUS) *)
  mutable cpu_time_rx : float;        (* when it was received *)
  mutable log_files : string option;  (* last LOGGER_STATUS filenames *)
  mutable last_reboot : float         (* time of the last AIRCRAFT_REBOOT sent *)
}

let reboot_states = Hashtbl.create 5

(* Ignore other signs of the same reboot (e.g. its new log file) during this time *)
let reboot_holdoff = 60.

let send_aircraft_reboot = fun ac_name st reason ->
  let now = Unix.gettimeofday () in
  if now -. st.last_reboot > reboot_holdoff then begin
    st.last_reboot <- now;
    fprintf stderr "A/C %s rebooted or started a new log file (%s)\n%!" ac_name reason;
    (* Forget the moved waypoints and setting values of before the reboot, the
     * A/C is back at its flight plan and default settings: GCSs reloading it
     * would otherwise get the old ones back (settings are sent as unknown
     * until the A/C reports them again) *)
    begin try
      let a = Hashtbl.find aircrafts ac_name in
      Hashtbl.reset a.waypoints;
      Array.fill a.dl_setting_values 0 (Array.length a.dl_setting_values) None
    with Not_found -> () end;
    try
      Ground_Pprz.message_send my_id "AIRCRAFT_REBOOT"
        [ "ac_id", PprzLink.String ac_name; "reason", PprzLink.String reason ]
    with _ -> () (* message not known by this pprzlink version *)
  end

let check_reboot = fun ac_name msg_name values ->
  let st =
    try Hashtbl.find reboot_states ac_name
    with Not_found ->
      let st = { cpu_time = None; cpu_time_rx = 0.; log_files = None; last_reboot = 0. } in
      Hashtbl.add reboot_states ac_name st;
      st in
  match msg_name with
  | "ROTORCRAFT_STATUS" | "ROVER_STATUS" ->
    (* cpu_time is an uint16 in seconds: it wraps after 18.2 hours. It can only
     * have wrapped when enough time passed since the last one (also after a
     * long link loss), otherwise a decrease is a reboot. *)
    let t = PprzLink.int_assoc "cpu_time" values
    and now = Unix.gettimeofday () in
    begin match st.cpu_time with
      | Some prev when t < prev &&
                       float prev +. (now -. st.cpu_time_rx) < 65536. -. 60. ->
        send_aircraft_reboot ac_name st "CPU_TIME"
      | _ -> ()
    end;
    st.cpu_time <- Some t;
    st.cpu_time_rx <- now
  | "LOGGER_STATUS" ->
    (* the logger sends "none" until the log file is opened *)
    let files = String.trim (PprzLink.string_of_value (List.assoc "filenames" values)) in
    if files <> "" && files <> "none" then begin
      begin match st.log_files with
        | Some prev when prev <> files -> send_aircraft_reboot ac_name st "NEW_LOG_FILE"
        | _ -> ()
      end;
      st.log_files <- Some files
    end
  | _ -> ()

(** Callback for a message from a registered A/C *)
let ac_msg = fun messages_xml logging ac_name ac ->
  let module Tele_Pprz = PprzLink.MessagesOfXml(struct let xml = messages_xml let name="telemetry" end) in
  fun ts m ->
    try
      let timestamp = try Some (float_of_string ts) with _ -> None in
      let (msg_id, values) = Tele_Pprz.values_of_string m in
      let msg = Tele_Pprz.message_of_id msg_id in
      log ?timestamp logging ac_name msg.PprzLink.name values;
      if not !udp_json_stream_disable then begin
        let json_name =
          try
            let a = Hashtbl.find aircrafts ac_name in
            sprintf "%s (%s)" a.name ac_name
          with _ -> ac_name
        in
        let t = time_of_timestamp timestamp in
        let json_msg = sprintf "{ \"%s\": %s, \"timestamp\": %f }" json_name (Tele_Pprz.json_of_message msg values) t in
        let len = String.length json_msg in
        let n = Unix.sendto udp_fd (Bytes.of_string json_msg) 0 len [] udp_sockaddr in
        assert(n = len)
      end;
      Parse_messages_v1.log_and_parse ac_name ac msg values;
      begin try check_reboot ac_name msg.PprzLink.name values
      with x -> fprintf stderr "check_reboot: %s\n%!" (Printexc.to_string x) end
    with
        Telemetry_error (ac_name, msg) ->
          Ground_Pprz.message_send my_id "TELEMETRY_ERROR" ["ac_id", PprzLink.String ac_name;"message", PprzLink.String msg];
          prerr_endline msg
      | PprzLink.Unknown_msg_name (x, c) ->
        fprintf stderr "Unknown message %s in class %s from %s: %s\n%!" x c ac_name m
      | x -> prerr_endline (Printexc.to_string x)

let send_fbw = fun a ->
  let values = [ "ac_id", PprzLink.String a.id;
                 "rc_mode", PprzLink.String a.fbw.rc_mode;
                 "rc_status", PprzLink.String a.fbw.rc_status;
                 "rc_rate", PprzLink.Int a.fbw.rc_rate ] in
  Ground_Pprz.message_send my_id "FLY_BY_WIRE"  values

let send_dl_values = fun a ->
  if a.nb_dl_setting_values > 0 then
    let csv = ref "" in
    for i = 0 to a.nb_dl_setting_values - 1 do
      match a.dl_setting_values.(i) with
      | None -> csv := sprintf "%s?," !csv
      | Some s -> csv := sprintf "%s%f," !csv s
    done;
    let vs = ["ac_id", PprzLink.String a.id; "values", PprzLink.String !csv] in
    Ground_Pprz.message_send my_id "DL_VALUES" vs

let send_svsinfo = fun a ->
  let svid = ref ""
  and flags= ref ""
  and qi = ref ""
  and cno = ref ""
  and elev = ref ""
  and azim = ref ""
  and age = ref "" in
  let concat = fun ref v ->
    ref := !ref ^ string_of_int v ^ "," in
  for i = 0 to gps_nb_channels - 1 do
    concat svid a.svinfo.(i).svid;
    concat flags a.svinfo.(i).flags;
    concat qi a.svinfo.(i).qi;
    concat cno a.svinfo.(i).cno;
    concat elev a.svinfo.(i).elev;
    concat azim a.svinfo.(i).azim;
    concat age a.svinfo.(i).age
  done;
  let f = fun s r -> (s, PprzLink.String !r) in
  let vs = ["ac_id", PprzLink.String a.id;
            "pacc", PprzLink.Int a.gps_Pacc;
            f "svid" svid; f "flags" flags; f "qi" qi;  f "msg_age" age;
            f "cno" cno; f "elev" elev; f "azim" azim] in
  Ground_Pprz.message_send my_id "SVSINFO" vs

let send_horiz_status = fun a ->
  match a.horiz_mode with
      Circle (geo, r) ->
        let vs = [ "ac_id", PprzLink.String a.id;
                   "circle_lat", PprzLink.Float ((Rad>>Deg)geo.posn_lat);
                   "circle_long", PprzLink.Float ((Rad>>Deg)geo.posn_long);
                   "radius", PprzLink.Int r ] in
        Ground_Pprz.message_send my_id "CIRCLE_STATUS" vs
    | Segment (geo1, geo2) ->
      let vs = [ "ac_id", PprzLink.String a.id;
                 "segment1_lat", PprzLink.Float ((Rad>>Deg)geo1.posn_lat);
                 "segment1_long", PprzLink.Float ((Rad>>Deg)geo1.posn_long);
                 "segment2_lat", PprzLink.Float ((Rad>>Deg)geo2.posn_lat);
                 "segment2_long", PprzLink.Float ((Rad>>Deg)geo2.posn_long) ] in
      Ground_Pprz.message_send my_id "SEGMENT_STATUS" vs
    | UnknownHorizMode -> ()

let send_survey_status = fun a ->
  match a.survey with
      None ->
        Ground_Pprz.message_send my_id "SURVEY_STATUS" ["ac_id", PprzLink.String a.id]
    | Some (geo1, geo2) ->
      let vs = [ "ac_id", PprzLink.String a.id;
                 "south_lat", PprzLink.Float ((Rad>>Deg)geo1.posn_lat);
                 "west_long", PprzLink.Float ((Rad>>Deg)geo1.posn_long);
                 "north_lat", PprzLink.Float ((Rad>>Deg)geo2.posn_lat);
                 "east_long", PprzLink.Float ((Rad>>Deg)geo2.posn_long) ] in
      Ground_Pprz.message_send my_id "SURVEY_STATUS" vs



let send_wind = fun a ->
  let id = a.id in
  try
    let (wind_cap_rad, wind_polar, mean, stddev, _nb_sample) = Wind.get id in
    let vs =
      ["ac_id", PprzLink.String id;
       "dir", PprzLink.Float ((Rad>>Deg)wind_cap_rad);
       "wspeed", PprzLink.Float wind_polar;
       "mean_aspeed", PprzLink.Float mean;
       "stddev", PprzLink.Float stddev] in
    Ground_Pprz.message_send my_id "WIND" vs;
    if !wind_info then begin
      (* WIND_INFO is the vector the wind blows to, north/east/down, NaN unknown *)
      let to_dir = wind_cap_rad +. Latlong.pi in
      let vs =
        ["ac_id", PprzLink.String id;
         "wind", PprzLink.Array [| PprzLink.Float (wind_polar *. cos to_dir);
                                   PprzLink.Float (wind_polar *. sin to_dir);
                                   PprzLink.Float nan |];
         "airspeed", PprzLink.Float nan;
         "temp", PprzLink.Float nan] in
      Dl_Pprz.message_send dl_id "WIND_INFO" vs
    end
  with
      _exc -> ()

let send_telemetry_status = fun a ->
  let id = a.id in
  let tl_payload = fun link_id datalink_status link_status ->
    let time_since_last_msg = if link_id = "no_id" then
            U.gettimeofday () -. a.last_msg_date
        else
            let tslm = U.gettimeofday () -. a.last_msg_date in
            let tsllm = U.gettimeofday () -. link_status.last_link_status_date +. (float_of_int link_status.rx_lost_time) in
            if tslm > tsllm then tslm else tsllm (* greatest time between last message and last message from this link *)
    in
    [ "ac_id", PprzLink.String id;
      "link_id", PprzLink.String link_id;
      "time_since_last_msg", PprzLink.Float (time_since_last_msg); (* don't use rx_lost_time from LINK_REPORT so it also works in simulation *)
      "rx_bytes", PprzLink.Int64 (Int64.of_int link_status.rx_bytes);
      "rx_msgs", PprzLink.Int64 (Int64.of_int link_status.rx_msgs);
      "rx_bytes_rate", PprzLink.Float link_status.rx_bytes_rate;
      "tx_msgs", PprzLink.Int64 (Int64.of_int link_status.tx_msgs);
      "uplink_lost_time", PprzLink.Int64 (Int64.of_int datalink_status.uplink_lost_time);
      "uplink_msgs", PprzLink.Int datalink_status.uplink_msgs;
      "downlink_msgs", PprzLink.Int datalink_status.downlink_msgs;
      "downlink_rate", PprzLink.Int datalink_status.downlink_rate;
      "ping_time", PprzLink.Float link_status.ping_time]
  in
  (* if no link send anyway for rx_lost_time with special link id *)
  if Hashtbl.length a.link_status = 0 then
    begin
      let vs = tl_payload "no_id" a.datalink_status (Aircraft_server.link_status_init ()) in
      Ground_Pprz.message_send my_id "TELEMETRY_STATUS" vs
    end
  else
    (* send telemetry status for each link *)
    Hashtbl.iter (fun link_id link_status ->
      try
        let vs = tl_payload (string_of_int link_id) a.datalink_status link_status in
        Ground_Pprz.message_send my_id "TELEMETRY_STATUS" vs
      with
          _exc -> ()
    ) a.link_status

let send_moved_waypoints = fun a ->
  Hashtbl.iter
    (fun wp_id wp ->
      let geo = wp.wp_geo in
      let vs =
        ["ac_id", PprzLink.String a.id;
         "wp_id", PprzLink.Int wp_id;
         "long", PprzLink.Float ((Rad>>Deg)geo.posn_long);
         "lat", PprzLink.Float ((Rad>>Deg)geo.posn_lat);
         "alt", PprzLink.Float wp.altitude;
         "ground_alt", PprzLink.Float (try float (Srtm.of_wgs84 geo) with _ -> a.ground_alt)] in
      Ground_Pprz.message_send my_id "WAYPOINT_MOVED" vs)
    a.waypoints


let send_aircraft_msg = fun ac ->
  try
    let a = Hashtbl.find aircrafts ac in
    let f = fun x -> PprzLink.Float x in
    let wgs84 = try a.pos with _ -> LL.make_geo 0. 0. in
    let values = ["ac_id", PprzLink.String ac;
                  "roll", f (Geometry_2d.rad2deg a.roll);
                  "pitch", f (Geometry_2d.rad2deg a.pitch);
                  "heading", f (Geometry_2d.rad2deg a.heading);
                  "lat", f ((Rad>>Deg)wgs84.posn_lat);
                  "long", f ((Rad>>Deg) wgs84.posn_long);
                  "unix_time", f a.unix_time;
                  "itow", PprzLink.Int64 a.itow;
                  "speed", f a.gspeed;
                  "airspeed", f a.airspeed; (* negative value is sent if no airspeed available *)
                  "course", f (Geometry_2d.rad2deg a.course);
                  "alt", f a.alt;
                  "agl", f a.agl;
                  "climb", f a.climb] in
    Ground_Pprz.message_send my_id "FLIGHT_PARAM" values;

    (** send ACINFO messages if more than one A/C registered *)
    if !ac_info && Hashtbl.length aircrafts > 1 then
      begin
        let cm_of_m_32 = fun f -> PprzLink.Int32 (Int32.of_int (truncate (100. *. f))) in
        let cm_of_m = fun f -> PprzLink.Int (truncate (100. *. f)) in
        if a.vehicle_type = FixedWing then
          let pos = LL.utm_of WGS84 a.pos in
          let ac_info = ["ac_id", PprzLink.String ac;
                         "utm_east", cm_of_m_32 pos.utm_x;
                         "utm_north", cm_of_m_32 pos.utm_y;
                         "utm_zone", PprzLink.Int pos.utm_zone;
                         "course", PprzLink.Int (truncate (10. *. (Geometry_2d.rad2deg a.course)));
                         "alt", cm_of_m_32 a.alt;
                         "speed", cm_of_m a.gspeed;
                         "climb", cm_of_m a.climb;
                         "itow", PprzLink.Int64 a.itow] in
          Dl_Pprz.message_send dl_id "ACINFO" ac_info;
        else
          let deg7_of_rad = fun f -> PprzLink.Int32 (Int32.of_float (Geometry_2d.rad2deg (f *. 1e7))) in
          let ac_info_lla = ["ac_id", PprzLink.String ac;
                             "lat", deg7_of_rad a.pos.posn_lat;
                             "lon", deg7_of_rad a.pos.posn_long;
                             "course", PprzLink.Int (truncate (10. *. (Geometry_2d.rad2deg a.course)));
                             "alt", cm_of_m_32 (a.alt -. a.d_hmsl); (* alt over ellipsoid *)
                             "speed", cm_of_m a.gspeed;
                             "climb", cm_of_m a.climb;
                             "itow", PprzLink.Int64 a.itow] in
          Dl_Pprz.message_send dl_id "ACINFO_LLA" ac_info_lla;
      end;

    if !Kml.enabled then
      Kml.update_ac a;

    begin
      match a.nav_ref with
          Some nav_ref ->
            let values = ["ac_id", PprzLink.String ac;
                          "cur_block", PprzLink.Int a.cur_block;
                          "cur_stage", PprzLink.Int a.cur_stage;
                          "stage_time", PprzLink.Int64 (Int64.of_int a.stage_time);
                          "block_time", PprzLink.Int64 (Int64.of_int a.block_time);
                          "target_lat", f ((Rad>>Deg)a.desired_pos.posn_lat);
                          "target_long", f ((Rad>>Deg)a.desired_pos.posn_long);
                          "target_alt", PprzLink.Float a.desired_altitude;
                          "target_climb", PprzLink.Float a.desired_climb;
                          "target_course", PprzLink.Float ((Rad>>Deg)a.desired_course);
                          "dist_to_wp", PprzLink.Float a.dist_to_wp
                         ] in
            Ground_Pprz.message_send my_id "NAV_STATUS" values
        | None -> () (* No nav_ref yet *)
    end;

    let values = ["ac_id", PprzLink.String ac;
                  "throttle", f a.throttle;
                  "throttle_accu", f a.throttle_accu;
                  "rpm", f a.rpm;
                  "temp", f a.temp;
                  "bat", f a.bat;
                  "amp", f a.amp;
                  "charge", f a.charge] in
    Ground_Pprz.message_send my_id "ENGINE_STATUS" values;

    let ap_mode = get_indexed_value ~text:(if a.ap_mode = -2 then "FAIL" else "UNK") (modes_of_aircraft a) a.ap_mode in
    let gaz_mode = get_indexed_value gaz_modes a.gaz_mode in
    let lat_mode = get_indexed_value lat_modes a.lateral_mode in
    let horiz_mode = get_indexed_value horiz_modes a.horizontal_mode in
    let gps_mode = get_indexed_value gps_modes a.gps_mode in
    let state_filter_mode = get_indexed_value state_filter_modes a.state_filter_mode
    and kill_mode = if a.kill_mode then "ON" else "OFF" in
    let values = ["ac_id", PprzLink.String ac;
                  "flight_time", PprzLink.Int64 (Int64.of_int a.flight_time);
                  "ap_mode", PprzLink.String ap_mode;
                  "gaz_mode", PprzLink.String gaz_mode;
                  "lat_mode", PprzLink.String lat_mode;
                  "horiz_mode", PprzLink.String horiz_mode;
                  "gps_mode", PprzLink.String gps_mode;
                  "state_filter_mode", PprzLink.String state_filter_mode;
                  "kill_mode", PprzLink.String kill_mode
                 ] in
    Ground_Pprz.message_send my_id "AP_STATUS" values;

    send_fbw a;
    send_horiz_status a;
    send_telemetry_status a

  with
      Not_found -> prerr_endline ac
    | x -> prerr_endline (Printexc.to_string x)

let send_aircraft_msg_slow = fun ac ->
  try
    let a = Hashtbl.find aircrafts ac in
    a.time_since_last_survey_msg <- a.time_since_last_survey_msg +. float aircraft_msg_slow_period /. 1000.;
    if a.time_since_last_survey_msg > 5. then (* FIXME Two missed messages *)
      a.survey <- None;
    send_survey_status a;
    send_svsinfo a;
    send_dl_values a;
    send_moved_waypoints a;
    if !Kml.enabled then
      Kml.update_waypoints a;
  with
      Not_found -> prerr_endline ac
    | x -> prerr_endline (Printexc.to_string x)

(** Check if it is a replayed A/C (c.f. sw/logalizer/play.ml) *)
let replayed = fun ac_id ->
  let n = String.length ac_id in
  if n > 6 && String.sub ac_id 0 6 = "replay" then
    (true, String.sub ac_id 6 (n - 6), "/var/replay/", ExtXml.parse_file (Env.paparazzi_home // "var/replay/conf/conf.xml"))
  else
    (false, ac_id, "", conf_xml)

(* Store of unknown received A/C ids. To be able to report an error only once *)
let unknown_aircrafts = Hashtbl.create 5

(* MD5 of the build each registered A/C runs, and its telemetry binding *)
let aircrafts_md5 = Hashtbl.create 5

(* Another MD5 received once from a registered A/C, it is reloaded when it is received again *)
let aircrafts_new_md5 = Hashtbl.create 5

let is_replayed_name = fun ac_id ->
  String.length ac_id > 6 && String.sub ac_id 0 6 = "replay"
let aircrafts_binding = Hashtbl.create 5

(* MD5 mismatches already reported, to report each one only once *)
let md5_mismatch_reported = Hashtbl.create 5

let hex_of_md5sum = fun alive_md5sum ->
  match alive_md5sum with
      PprzLink.Array array ->
        String.concat "" (Array.to_list (Array.map (fun v -> sprintf "%02x" (PprzLink.int_of_value v)) array))
    | _ -> ""

(** Send a warning to the operators (shown in the GCS chat) and on stderr *)
let warn_operators = fun msg ->
  fprintf stderr "%s\n%!" msg;
  Ground_Pprz.message_send my_id "INFO_MSG_GROUND"
    [ "dest", PprzLink.String "0";
      "source", PprzLink.String "server";
      "msg", PprzLink.String msg ]

(* Intruders (external aircrafts), e.g. received via ADS-B *)
let intruders = Hashtbl.create 3

let get_conf = fun real_id id conf_xml ->
  try
    ExtXml.child conf_xml "aircraft" ~select:(fun x -> ExtXml.attrib x "ac_id" = id)
  with
      Not_found ->
        Hashtbl.add unknown_aircrafts real_id ();
        failwith (sprintf "Error: A/C '%s' not found" id)

let check_md5sum = fun ac_name alive_md5sum aircraft_conf_dir ->
  (* Read the digest generated by sw/tools/gen_aircraft *)
  let f = open_in (aircraft_conf_dir // "aircraft.md5") in
  let md5sum = input_line f in
  close_in f;

  try
    match alive_md5sum with
        PprzLink.Array array ->
          let n = Array.length array in
          assert(n = String.length md5sum / 2);
          for i = 0 to n - 1 do
            let x = int_of_string (sprintf "0x%c%c" md5sum.[2*i] md5sum.[2*i+1]) in
            assert (x = PprzLink.int_of_value array.(i))
          done
      | _ -> failwith "Array expected here"
  with _ ->
    try
      match alive_md5sum with
          PprzLink.Array array ->
            let n = Array.length array in
            assert(n = String.length md5sum / 2);
            for i = 0 to n - 1 do
              let x = 0 in
              assert (x = PprzLink.int_of_value array.(i))
            done;
            fprintf stderr "MD5 is ZERO, be carefull with configurations\n%!"
        | _ -> failwith "Array expected here"
    with _ ->
      let error_message = sprintf "WARNING: live md5 signature for %s does not match current configuration, please reload your code (disable check with -no_md5_check option)" ac_name in
      if !no_md5_check then
        fprintf stderr "%s; continuing anyway as requested\n%!" error_message
      else begin
        let live_md5 = hex_of_md5sum alive_md5sum in
        if (try Hashtbl.find md5_mismatch_reported ac_name <> live_md5 with Not_found -> true) then begin
          Hashtbl.replace md5_mismatch_reported ac_name live_md5;
          warn_operators (sprintf "A/C %s runs a different build than the one in var/ (MD5 mismatch), rebuild or reflash it" ac_name)
        end;
        failwith  error_message
      end


(* Root folder of the configuration used by each registered A/C, when not var/ (see [replayed]) *)
let aircrafts_root_dir = Hashtbl.create 5

(* Name and MD5 of the build in var/ when each A/C was registered, to reload it after a rebuild *)
let aircrafts_var_md5 = Hashtbl.create 5

let write_xml = fun file xml ->
  ignore (Sys.command (sprintf "mkdir -p %s" (Filename.quote (Filename.dirname file))));
  let f = open_out file in
  output_string f (Xml.to_string_fmt xml);
  close_out f

(** Unpack an archived configuration (see Conf_archive) in var/archive/<md5>/, with the same
 * layout as var/ and conf/ (like var/replay/), returns this root folder *)
let unpack_archive = fun conf md5 archive_xml ->
  let root_dir = Conf_archive.unpack_dir md5 ^ "/" in
  let root = Env.paparazzi_home // root_dir in
  let ac_name = ExtXml.attrib conf "name" in
  let ac_dir = root // "var" // "aircrafts" // ac_name in
  let fp_dump = ac_dir // "flight_plan.xml" in
  (* the dumped flight plan is written last, an unpacked archive has it *)
  if not (Sys.file_exists fp_dump) then begin
    let archived = ExtXml.child archive_xml "conf" in
    let write = fun attrib tag ->
      try
        let xml = ExtXml.child archived tag in
        let file = ExtXml.attrib conf attrib in
        write_xml (root // "conf" // file) xml;
        write_xml (ac_dir // "conf" // file) xml
      with Not_found | ExtXml.Error _ -> () in
    write "airframe" "airframe";
    write "radio" "radio";
    write_xml (ac_dir // "settings.xml") (ExtXml.child archived "settings");
    write_xml (root // "var" // "messages.xml") (ExtXml.child archive_xml "protocol");
    let f = open_out (ac_dir // "conf" // "aircraft.md5") in
    fprintf f "%s\n" md5;
    close_out f;
    (* the flight plan is dumped (indexes of blocks and waypoints) as gen_aircraft does;
     * procedures are already included, except in older archives (then from the current conf/) *)
    let fp_attrib = ExtXml.attrib conf "flight_plan" in
    let fp_dir = Filename.dirname (Env.paparazzi_conf // fp_attrib) in
    let fp = Fp_proc.process_includes fp_dir (ExtXml.child archived "flight_plan") in
    let fp_file = root // "conf" // fp_attrib in
    write_xml fp_file fp;
    let tmp = fp_dump ^ ".tmp" in
    let c = sprintf "%s %s %s" Env.dump_fp (Filename.quote fp_file) (Filename.quote tmp) in
    if Sys.command c <> 0 then failwith c;
    Sys.rename tmp fp_dump
  end;
  root_dir

(** Root folder of the configuration of an A/C: the archived configuration of the build it
 * runs if it is not the build in var/ (MD5 mismatch) and it has been archived, else [root_dir] *)
let root_dir_of_build = fun real_id conf root_dir alive_md5sum ->
  let ac_name = ExtXml.attrib conf "name" in
  let live_md5 = hex_of_md5sum alive_md5sum in
  Hashtbl.remove archived_confs ac_name;
  match Conf_archive.for_aircraft ac_name live_md5 with
  | None -> root_dir
  | Some archive ->
    try
      let archive_xml = Conf_archive.load archive in
      let root_dir = unpack_archive conf live_md5 archive_xml in
      Hashtbl.replace archived_confs ac_name
        (ExtXml.child archive_xml "conf", ExtXml.child archive_xml "protocol");
      if (try Hashtbl.find md5_mismatch_reported real_id <> live_md5 with Not_found -> true) then begin
        Hashtbl.replace md5_mismatch_reported real_id live_md5;
        warn_operators (sprintf "A/C %s runs another build than the one in var/ (MD5 mismatch), using its archived configuration of %s" real_id (Conf_archive.date_of_file archive))
      end;
      root_dir
    with e ->
      fprintf stderr "Could not use the archived configuration %s: %s\n%!" archive (Printexc.to_string e);
      root_dir

(** Whether the attitude of an A/C is shown in ZXY eulers rather than ZYX: for the vehicles that
 * pitch 90 deg (tailsitters), whose ZYX heading is undefined there.
 * ATTITUDE_EULER_ORDER (ZXY or ZYX) of the GCS section of the airframe if set, else ZXY if
 * guidance_indi_hybrid_tailsitter is loaded in a target. [airframe_xml] is the airframe of the
 * build, its modules are resolved as gen_aircraft does *)
let tailsitter_module = "guidance_indi_hybrid_tailsitter"
let eulers_zxy_of_airframe = fun ac_id airframe_xml ->
  let order =
    try
      let af = Airframe.expand_includes ac_id airframe_xml in
      let name_is = fun n x -> ExtXml.attrib_or_default x "name" "" = n in
      let gcs = ExtXml.child af ~select:(name_is "GCS") "section" in
      let d = ExtXml.child gcs ~select:(name_is "ATTITUDE_EULER_ORDER") "define" in
      Some (String.uppercase_ascii (String.trim (ExtXml.attrib d "value")))
    with _ -> None in
  match order with
  | Some "ZXY" -> true
  | Some "ZYX" -> false
  | _ ->
    begin match order with
    | Some o -> fprintf stderr "A/C %s: ATTITUDE_EULER_ORDER '%s' is not ZXY or ZYX, ignored\n%!" ac_id o
    | None -> () end;
    try
      let config_by_target = Hashtbl.create 5 in
      ignore (Aircraft.sort_airframe_by_target config_by_target (Some (Airframe.from_xml airframe_xml)));
      Aircraft.resolve_modules_dep config_by_target "none" "";
      Hashtbl.fold (fun _ c found ->
        found || List.exists (fun (lt, m) -> lt <> Aircraft.Unloaded && m.Module.name = tailsitter_module)
          c.Aircraft.modules) config_by_target false
    with e ->
      fprintf stderr "A/C %s: modules of the airframe not resolved (%s), attitude shown in ZYX eulers\n%!"
        ac_id (Printexc.to_string e);
      false

let new_aircraft = fun get_alive_md5sum real_id ->
  let is_replayed, id, root_dir, conf_xml = replayed real_id in
  let conf = get_conf real_id id conf_xml in
  let ac_name = ExtXml.attrib conf "name" in
  let was_archived = Hashtbl.mem archived_confs ac_name in
  let root_dir =
    if is_replayed then root_dir
    else root_dir_of_build real_id conf root_dir (get_alive_md5sum ()) in
  if root_dir <> "" then Hashtbl.replace aircrafts_root_dir real_id root_dir
  else Hashtbl.remove aircrafts_root_dir real_id;
  (* the log header describes the configuration the A/C runs *)
  if was_archived || Hashtbl.mem archived_confs ac_name then rewrite_log_header ();
  if not is_replayed then
    Hashtbl.replace aircrafts_var_md5 real_id (ac_name, Conf_archive.current_md5 ac_name);
  let var_aircraft_dir = Env.paparazzi_home // root_dir // "var" // "aircrafts" // ac_name in

  let fp_file =  var_aircraft_dir // "flight_plan.xml" in
  let xml_fp = ExtXml.child (ExtXml.parse_file fp_file) "flight_plan" in

  let aircraft_conf_dir = var_aircraft_dir // "conf" in
  let airframe_file =  aircraft_conf_dir // ExtXml.attrib conf "airframe" in
  let airframe_xml = ExtXml.parse_file airframe_file in

  if not is_replayed then
    check_md5sum real_id (get_alive_md5sum ()) aircraft_conf_dir;

  let ac = Aircraft_server.new_aircraft real_id ac_name xml_fp airframe_xml in
  ac.eulers_zxy <- eulers_zxy_of_airframe id airframe_xml;
  if ac.eulers_zxy then
    printf "A/C %s: attitude shown in ZXY eulers (tailsitter)\n%!" ac_name;
  let update = fun () ->
    for i = 0 to Array.length ac.svinfo - 1 do
      ac.svinfo.(i).age <-  ac.svinfo.(i).age + 1;
    done in

  ignore (ac.ap_modes <- try
    let ac = Aircraft.parse_aircraft ~parse_af:true ~parse_ap:true "" conf in
    match ac.Aircraft.autopilots with
    | None -> None
    | Some [(_, ap)] -> Some (modes_from_autopilot ap.Autopilot.xml)
    | _ -> None (* more than one *)
  with _ -> None);

  ac.periodic_callbacks <- Glib.Timeout.add ~ms:1000 ~callback:(fun _ -> update (); true) :: ac.periodic_callbacks;

  (* messages of the A/C in a replayed log if it ran another build (see sw/logalizer/play_core.ml) *)
  let messages_file =
    if Sys.file_exists (var_aircraft_dir // "messages.xml") then var_aircraft_dir // "messages.xml"
    else Env.paparazzi_home // root_dir // "var" // "messages.xml" in
  let messages_xml = ExtXml.parse_file messages_file in
  ac, messages_xml

let wind_clear = fun _sender vs ->
  Wind.clear (PprzLink.string_assoc "ac_id" vs)

let periodic = fun period cb ->
  Glib.Timeout.add ~ms:period ~callback:(fun () -> cb (); true)


let register_periodic = fun ac x ->
  ac.periodic_callbacks <- x :: ac.periodic_callbacks

let register_aircraft = fun name a ->
  Hashtbl.add aircrafts name a;
  register_periodic a (periodic aircraft_msg_period (fun () -> send_aircraft_msg name));
  register_periodic a (periodic aircraft_msg_slow_period (fun () -> send_aircraft_msg_slow name));
  register_periodic a (periodic wind_msg_period (fun () -> send_wind a));
  Wind.new_ac name 36;

  if !Kml.enabled then
    Kml.build_files a


(** Forget a registered A/C: stop its periodic callbacks and its telemetry binding *)
let unregister_aircraft = fun name ->
  begin try
    let ac = Hashtbl.find aircrafts name in
    List.iter Glib.Timeout.remove ac.periodic_callbacks;
    ac.periodic_callbacks <- []
  with Not_found -> () end;
  begin try Ivy.unbind (Hashtbl.find aircrafts_binding name) with Not_found -> () end;
  Hashtbl.remove aircrafts_binding name;
  Hashtbl.remove aircrafts_md5 name;
  Hashtbl.remove aircrafts_new_md5 name;
  Hashtbl.remove aircrafts_var_md5 name;
  Hashtbl.remove reboot_states name;
  Hashtbl.remove aircrafts name

(** Identifying message from an A/C *)
let ident_msg = fun log timestamp name vs ->
  try
    let alive_md5sum = try PprzLink.assoc "md5sum" vs with Not_found -> PprzLink.Array [||] in
    let live_md5 = hex_of_md5sum alive_md5sum in
    let changed = not (is_replayed_name name) && live_md5 <> "" && Hashtbl.mem aircrafts name &&
      (try Hashtbl.find aircrafts_md5 name <> live_md5 with Not_found -> false) in
    (* only after the new MD5 is received twice, so a corrupted ALIVE does not remove the A/C *)
    let confirmed = changed && (try Hashtbl.find aircrafts_new_md5 name = live_md5 with Not_found -> false) in
    if changed && not confirmed then Hashtbl.replace aircrafts_new_md5 name live_md5
    else Hashtbl.remove aircrafts_new_md5 name;
    (* The build in var/ changed (rebuilt) while the A/C still runs its build: reload its configuration
     * from var/ or its archive. Not when it can't be found, the A/C would not be registered again *)
    let rebuilt = not changed && Hashtbl.mem aircrafts name &&
      (try
        let (ac_name, var_md5) = Hashtbl.find aircrafts_var_md5 name in
        let new_var_md5 = Conf_archive.current_md5 ac_name in
        new_var_md5 <> var_md5 && new_var_md5 <> "" &&
        (Hashtbl.replace aircrafts_var_md5 name (ac_name, new_var_md5); (* only once *)
         live_md5 = new_var_md5 || Conf_archive.for_aircraft ac_name live_md5 <> None)
      with Not_found -> false) in
    (* A/C rebooted with another build: reload its configuration, GCSs reload it on NEW_AIRCRAFT *)
    if confirmed || rebuilt then begin
      if confirmed then
        warn_operators (sprintf "A/C %s runs another build (MD5 changed), reloading its configuration" name)
      else
        warn_operators (sprintf "A/C %s: the build in var/ changed, reloading its configuration" name);
      Hashtbl.replace aircrafts_md5 name live_md5; (* only once *)
      (* not from within this Ivy callback, the A/C binding also matches this message;
       * the A/C is registered again on its next ALIVE *)
      ignore (Glib.Timeout.add ~ms:0 ~callback:(fun () ->
        unregister_aircraft name;
        Ground_Pprz.message_send my_id "AIRCRAFT_DIE" ["ac_id", PprzLink.String name];
        false))
    end;
    if not (Hashtbl.mem aircrafts name) &&
      not (Hashtbl.mem unknown_aircrafts name) then
      let get_md5sum = fun () -> alive_md5sum in
      let ac, messages_xml = new_aircraft get_md5sum name in
      Hashtbl.remove md5_mismatch_reported name;
      let ac_msg_closure = ac_msg messages_xml log name ac in
      let tsregexp = if timestamp then "(([0-9]+\\.[0-9]+) )?" else "" in
      let b =
        Ivy.bind (fun _ args -> if timestamp then ac_msg_closure args.(1) args.(2) else ac_msg_closure "" args.(0))
        (sprintf "^%s%s +(.*)" tsregexp name) in
      Hashtbl.replace aircrafts_binding name b;
      Hashtbl.replace aircrafts_md5 name live_md5;
      register_aircraft name ac;
      Ground_Pprz.message_send my_id "NEW_AIRCRAFT" ["ac_id", PprzLink.String name]
  with
      exc -> prerr_endline (Printexc.to_string exc)

let new_color = fun () ->
  sprintf "#%02x%02x%02x" (Random.int 256) (Random.int 256) (Random.int 256)

(* Waits for new aircrafts *)
let listen_acs = fun log timestamp ->
  (** Wait for any message (they all are identified with the A/C) *)
  ignore (Tm_Pprz.message_bind "ALIVE" (ident_msg log timestamp));
  if !replay_old_log then
    ignore (Tm_Pprz.message_bind "PPRZ_MODE" (ident_msg log timestamp))

(* Remove aicraft on AIRCRAFT_DIE message.  *)
let remove_aircraft = fun _sender vs ->
  let ac_id = PprzLink.string_assoc "ac_id" vs in
  unregister_aircraft ac_id

let send_intruder_acinfo = fun id intruder ->
  let cm_of_m_32 = fun f -> PprzLink.Int32 (Int32.of_int (truncate (100. *. f))) in
  let cm_of_m = fun f -> PprzLink.Int (truncate (100. *. f)) in
  let pos = LL.utm_of WGS84 intruder.Intruder.pos in
  (* TODO: find a better way to map intruders to AC_IDs *)
  let ac_id = 200 + ((int_of_string id) mod 50) in
  let ac_info = ["ac_id", PprzLink.Int ac_id;
                 "utm_east", cm_of_m_32 pos.utm_x;
                 "utm_north", cm_of_m_32 pos.utm_y;
                 "course", PprzLink.Int (truncate (10. *. (Geometry_2d.rad2deg intruder.Intruder.course)));
                 "alt", cm_of_m_32 intruder.Intruder.alt;
                 "speed", cm_of_m intruder.Intruder.gspeed;
                 "climb", cm_of_m intruder.Intruder.climb;
                 "itow", PprzLink.Int64 intruder.Intruder.itow] in
  Dl_Pprz.message_send dl_id "ACINFO" ac_info

let periodic_handle_intruders = fun () ->
  (* remove old intruders after 10s *)
  Hashtbl.iter
    (fun id i ->
      if (U.gettimeofday () -. i.Intruder.unix_time) > 10.0 then begin
        (*prerr_endline (sprintf "remove intruder %s" id);*)
        Hashtbl.remove intruders id
      end;
    ) intruders;
  (* send ACINFO for each active intruder *)
  Hashtbl.iter (send_intruder_acinfo) intruders

let add_intruder = fun vs ->
  let id = PprzLink.string_assoc "id" vs in
  let name = PprzLink.string_assoc "name" vs in
  let intruder = Intruder.new_intruder id name in
  Hashtbl.add intruders id intruder

let update_intruder = fun logging _sender vs ->
  try
    let id = PprzLink.string_assoc "id" vs in
    (*prerr_endline (sprintf "update_intruder %s" id);*)
    if not (Hashtbl.mem intruders id) then
      add_intruder vs;
    let i = Hashtbl.find intruders id in
    let lat = PprzLink.int_assoc "lat" vs
    and lon = PprzLink.int_assoc "lon" vs in
    let geo = make_geo_deg (float lat /. 1e7) (float lon /. 1e7) in
    i.Intruder.pos <- geo;
    i.Intruder.alt <- float (PprzLink.int_assoc "alt" vs) /. 1000.;
    i.Intruder.course <- PprzLink.float_assoc "course" vs;
    i.Intruder.gspeed <- PprzLink.float_assoc "speed" vs;
    i.Intruder.climb <- PprzLink.float_assoc "climb" vs;
    i.Intruder.unix_time <- U.gettimeofday ();
    log logging "ground" "INTRUDER" vs
  with
    Failure msg ->
      prerr_endline ("Error parsing INTRUDER message: "^msg)

(* listen for intruders and log them *)
let listen_intruders = fun log ->
  ignore(Ground_Pprz.message_bind "INTRUDER" (update_intruder log))

let send_config = fun http _asker args ->
  let real_id = PprzLink.string_assoc "ac_id" args in
  try
    let _is_replayed, ac_id, root_dir, conf_xml = replayed real_id in
    let root_dir = try Hashtbl.find aircrafts_root_dir real_id with Not_found -> root_dir in

    let conf = ExtXml.child conf_xml "aircraft" ~select:(fun x -> ExtXml.attrib x "ac_id" = ac_id) in
    let ac_name = ExtXml.attrib conf "name" in
    let protocol =
      if http then
        sprintf "http://%s:%d" !hostname !port
      else
        sprintf "file://%s" Env.paparazzi_home in
    let prefix = fun s -> sprintf "%s/%s%s" protocol root_dir s in

    (** Expanded flight plan and settings have been compiled in var/ (or unpacked from an archive) *)
    let fp = prefix ("var" // "aircrafts" // ac_name // "flight_plan.xml")
    and af = prefix ("conf" // ExtXml.attrib conf "airframe")
    and rc = prefix ("conf" // ExtXml.attrib conf "radio")
    and settings = prefix ("var" // "aircrafts" // ac_name // "settings.xml") in
    let col = try Xml.attrib conf "gui_color" with _ -> new_color () in
    let ac_name = try Xml.attrib conf "name" with _ -> "" in
    let values =
      [ "ac_id", PprzLink.String real_id;
        "flight_plan", PprzLink.String fp;
        "airframe", PprzLink.String af;
        "radio", PprzLink.String rc;
        "settings", PprzLink.String settings;
        "default_gui_color", PprzLink.String col;
        "ac_name", PprzLink.String ac_name ] in
    (* the order of the eulers of the attitude shown (see eulers_zxy_of_airframe), for the GCS that
     * read it from the telemetry; not in the CONFIG of older message definitions *)
    if List.mem_assoc "attitude_euler_order" (snd (Ground_Pprz.message_of_name "CONFIG")).PprzLink.fields then
      let eulers_zxy =
        try (Hashtbl.find aircrafts real_id).eulers_zxy with Not_found ->
          (* not registered yet: the airframe of the CONFIG *)
          let af_file = Env.paparazzi_home // root_dir // "conf" // ExtXml.attrib conf "airframe" in
          try eulers_zxy_of_airframe ac_id (ExtXml.parse_file af_file) with _ -> false in
      values @ [ "attitude_euler_order", PprzLink.String (if eulers_zxy then "ZXY" else "ZYX") ]
    else values
  with
      Not_found ->
        failwith (sprintf "ground UNKNOWN %s" real_id)

let ivy_server = fun http ->
  ignore (Ground_Pprz.message_answerer my_id "AIRCRAFTS" send_aircrafts_msg);
  ignore (Ground_Pprz.message_answerer my_id "CONFIG" (send_config http))

(** Convert to cm, with rounding *)
let cm_of_m = fun f -> PprzLink.Int (truncate ((100. *. f) +. 0.5))

(** Convert to mm, with rounding *)
let mm_of_m_32 = fun f -> PprzLink.Int32 (Int32.of_int (truncate ((1000. *. f) +. 0.5)))

(** Got a ground.MOVE_WAYPOINT and send a datalink.MOVE_WP *)
let move_wp = fun logging _sender vs ->
  let f = fun a -> List.assoc a vs
  and ac_id = PprzLink.string_assoc "ac_id" vs
  and deg7 = fun f -> PprzLink.Int32 (Int32.of_float (PprzLink.float_assoc f vs *. 1e7)) in
  let vs = [ "wp_id", f "wp_id";
             "ac_id", PprzLink.String ac_id;
             "lat", deg7 "lat";
             "lon", deg7 "long";
             "alt", mm_of_m_32 (PprzLink.float_assoc "alt" vs) ] in
  Dl_Pprz.message_send dl_id "MOVE_WP" vs;
  log logging ac_id "MOVE_WP" vs

(** Got a INFO_MSG_GROUND, and send an INFO_MSG_UP *)
let info_msg_ground = fun logging _sender vs ->
  let dest = PprzLink.string_assoc "dest" vs in

  let name, fd = match (Str.split (Str.regexp ":") dest) with
    | [name; fd] -> (name, int_of_string fd)
    | [name] -> (name, 0)
    | _ -> failwith "invalid dest"
  in

  try
    let ac_id = int_of_string name in
    let msg = PprzLink.string_assoc "msg" vs in
    let vs = [  "ac_id", PprzLink.Int ac_id;
                "fd", PprzLink.Int fd;
                "msg", PprzLink.String msg] in
    Dl_Pprz.message_send dl_id "INFO_MSG_UP" vs;
    log logging name "INFO_MSG_UP" vs
  with _ -> ()


(** Got a DL_EMERGENCY_CMD, and send an EMERGENCY_CMD *)
let emergency_cmd = fun logging _sender vs ->
  let ac_id = PprzLink.string_assoc "ac_id" vs in
  let vs = [ "ac_id", PprzLink.String ac_id;
             "cmd", List.assoc "cmd" vs] in
  Dl_Pprz.message_send dl_id "EMERGENCY_CMD" vs;
  log logging ac_id "EMERGENCY_CMD" vs

(** Got a DL_SETTING, and send an SETTING *)
let setting = fun logging _sender vs ->
  let ac_id = PprzLink.string_assoc "ac_id" vs in
  let vs = [ "index", List.assoc "index" vs;
             "ac_id", PprzLink.String ac_id;
             "value", List.assoc "value" vs] in
  Dl_Pprz.message_send dl_id "SETTING" vs;
  log logging ac_id "SETTING" vs;
  try
    (* mark the setting as not yet confirmed *)
    let ac = Hashtbl.find aircrafts ac_id in
    let idx = PprzLink.int_of_value (List.assoc "index" vs) in
    ac.dl_setting_values.(idx) <- None
  with Not_found -> ()


(** Got a GET_DL_SETTING, and send an GET_SETTING *)
let get_setting = fun logging _sender vs ->
  let ac_id = PprzLink.string_assoc "ac_id" vs in
  let vs = [ "index", List.assoc "index" vs;
             "ac_id", PprzLink.String ac_id ] in
  Dl_Pprz.message_send dl_id "GET_SETTING" vs;
  log logging ac_id "GET_SETTING" vs;
  try
    (* mark the setting as not yet confirmed *)
    let ac = Hashtbl.find aircrafts ac_id in
    let idx = PprzLink.int_of_value (List.assoc "index" vs) in
    ac.dl_setting_values.(idx) <- None
  with Not_found -> ()


(** Got a JUMP_TO_BLOCK, and send an BLOCK *)
let jump_block = fun logging _sender vs ->
  let ac_id = PprzLink.string_assoc "ac_id" vs in
  let vs = ["block_id", List.assoc "block_id" vs; "ac_id", PprzLink.String ac_id] in
  Dl_Pprz.message_send dl_id "BLOCK" vs;
  log logging ac_id "BLOCK" vs

(** Got a RAW_DATALINK, send its contents *)
let raw_datalink = fun logging _sender vs ->
  let ac_id = PprzLink.string_assoc "ac_id" vs
  and m = Bytes.of_string (PprzLink.string_assoc "message" vs) in
  for i = 0 to Bytes.length m - 1 do
    if Bytes.get m i = ';' then Bytes.set m i ' '
  done;
  let msg_id, vs = Dl_Pprz.values_of_string (Bytes.to_string m) in
  let msg = Dl_Pprz.message_of_id msg_id in
  Dl_Pprz.message_send dl_id msg.PprzLink.name vs;
  log logging ac_id msg.PprzLink.name vs

(** Got a LINK_REPORT, update state but don't send (done asynchronously) *)
let link_report = fun logging _sender vs ->
  let ac_id = PprzLink.string_assoc "ac_id" vs
  and link_id = int_of_string (PprzLink.string_assoc "link_id" vs) in
  try
    let ac = Hashtbl.find aircrafts ac_id in
    let link_status = {
      last_link_status_date = U.gettimeofday ();
      Aircraft_server.rx_lost_time = PprzLink.int_assoc "rx_lost_time" vs;
      rx_bytes = PprzLink.int_assoc "rx_bytes" vs;
      rx_msgs = PprzLink.int_assoc "rx_msgs" vs;
      rx_bytes_rate = PprzLink.float_assoc "rx_bytes_rate" vs;
      tx_msgs = PprzLink.int_assoc "tx_msgs" vs;
      ping_time = PprzLink.float_assoc "ping_time" vs;
    } in
    Hashtbl.replace ac.link_status link_id link_status;
    log logging ac_id "LINK_REPORT" vs
  with _ -> ()


(** Got a LOG_MARK, log it under the aircraft it names, or under all aircraft if it names none *)
let log_mark = fun logging _sender vs ->
  (* a string as on the Ivy bus: quoted if it has spaces, "" if empty *)
  let ivy_string = fun s ->
    let s = String.trim (Str.global_replace (Str.regexp "\"") "" s) in
    if s = "" then "\"\""
    else if String.contains s ' ' || String.contains s '\t' then "\"" ^ s ^ "\""
    else s in
  let field = fun f -> ivy_string (try PprzLink.string_assoc f vs with _ -> "") in
  let ac_id = Str.global_replace (Str.regexp "\"") "" (field "ac_id") in
  let ac_ids =
    if ac_id <> "" then [ac_id]
    else
      let l = Hashtbl.fold (fun id _ l -> id :: l) aircrafts [] in
      if l = [] then ["ground"] else List.sort compare l in
  let t = try PprzLink.float_assoc "unix_time" vs with _ -> U.gettimeofday () in
  List.iter (fun id ->
    let vs = [ "unix_time", PprzLink.String (sprintf "%.3f" t);
               "source", PprzLink.String (field "source");
               "ac_id", PprzLink.String (if id = "ground" then "\"\"" else id);
               "text", PprzLink.String (field "text") ] in
    log logging id "LOG_MARK" vs) ac_ids

(** Get the 'ground' uplink messages, log them and send 'datalink' messages *)
let ground_to_uplink = fun logging ->
  let bind_log_and_send = fun name handler ->
    ignore (Ground_Pprz.message_bind name (handler logging)) in
  bind_log_and_send "MOVE_WAYPOINT" move_wp;
  bind_log_and_send "DL_EMERGENCY_CMD" emergency_cmd;
  bind_log_and_send "DL_SETTING" setting;
  bind_log_and_send "GET_DL_SETTING" get_setting;
  bind_log_and_send "JUMP_TO_BLOCK" jump_block;
  bind_log_and_send "RAW_DATALINK" raw_datalink;
  bind_log_and_send "INFO_MSG_GROUND" info_msg_ground;
  bind_log_and_send "LINK_REPORT" link_report;
  bind_log_and_send "LOG_MARK" log_mark


(* main loop *)
let () =
  let ivy_bus = ref Defivybus.default_ivy_bus
  and logging = ref true
  and http = ref false
  and timestamp = ref false in

  let options =
    [ "-b", Arg.String (fun x -> ivy_bus := x), (sprintf "Bus\tDefault is %s" !ivy_bus);
      "-http", Arg.Set http, "Send http: URLs (default is file:)";
      "-hostname", Arg.Set_string hostname, "<hostname> Set the address for the http server";
      "-port", Arg.Set_int port, (sprintf "<port> Set http port for serving XML and KML files (default is %d)" !port);
      "-kml", Arg.Set Kml.enabled, "Enable KML file updating";
      "-kml_no_http", Arg.Set Kml.no_http, "KML without web server (local files only)";
      "-n", Arg.Clear logging, "Disable log";
      "-timestamp", Arg.Set timestamp, "Bind on timestampped messages";
      "-no_md5_check", Arg.Set no_md5_check, "Disable safety matching of live and current configurations";
      "-noac_info", Arg.Clear ac_info, "Disables AC traffic info (uplink).";
      "-log_name", Arg.Set_string log_name_arg, "Name for output log (Time stamp will be";
      "-udp_json_stream_addr", Arg.Set_string udp_json_stream_addr, "Address of the server to stream udp JSON telemetry messages (default is localhost)";
      "-udp_json_stream_port", Arg.Set_int udp_json_stream_port, "Port of the server to stream udp JSON telemetry messages (default is 9870)";
      "-udp_json_stream_disable", Arg.Set udp_json_stream_disable, "Disable udp JSON stream";
      "-wind_info", Arg.Set wind_info, "Send the wind estimated from the tracks to the aircraft (WIND_INFO)";
      "-replay_old_log", Arg.Set replay_old_log, "Enable aircraft registering on PPRZ_MODE messages"] in

  Arg.parse
    options
    (fun x -> Printf.fprintf stderr "%s: Warning: Don't do anything with '%s' argument\n" Sys.argv.(0) x)
    "Usage: ";

  Ivy.init "Paparazzi server" "READY" (fun _ _ -> ());
  Ivy.start !ivy_bus;

  let logging =
    if !logging then
      (* Opens the log file *)
      Some (logger ())
    else
      None in

  (* Waits for new aircrafts *)
  listen_acs logging !timestamp;

  ignore(Ground_Pprz.message_bind "AIRCRAFT_DIE" remove_aircraft);
  ignore(Ground_Pprz.message_bind "WIND_CLEAR" wind_clear);

  (* wait for new external vehicles/intruders *)
  listen_intruders logging;

  (* Forward messages from ground agents to vehicles *)
  ground_to_uplink logging;

  (* call periodic_handle_intruders every second *)
  ignore (Glib.Timeout.add ~ms:1000 ~callback:(fun () -> periodic_handle_intruders (); true));

  (* Waits for client configurations requests on the Ivy bus *)
  ivy_server !http;

  let loop = Glib.Main.create true in
  while Glib.Main.is_running loop do ignore (Glib.Main.iteration true) done
