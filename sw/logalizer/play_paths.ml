(* Initialize the legacy libraries before they resolve their data files. *)
let (//) = Filename.concat

let () =
  let root = Filename.dirname Sys.executable_name // "../.." in
  if Sys.file_exists (root // "sw/logalizer/Makefile") then begin
    let local_default name marker =
      match Sys.getenv_opt name with
      | Some path when path <> "" && Sys.file_exists (path // marker) -> path
      | _ -> Unix.putenv name root; root
    in
    let src = local_default "PAPARAZZI_SRC" "sw" in
    let home = local_default "PAPARAZZI_HOME" "data/pictures/penguin_icon_rep.png" in
    let definitions = src // "sw/ext/pprzlink/message_definitions/v1.0" in
    if Sys.getenv_opt "PPRZLINK_DIR" = None
       && not (Sys.file_exists (home // "var/messages.xml"))
       && Sys.file_exists (definitions // "messages.xml") then
      Unix.putenv "PPRZLINK_DIR" definitions
  end
