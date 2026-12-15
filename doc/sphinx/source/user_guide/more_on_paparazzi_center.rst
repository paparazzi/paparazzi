.. user_guide more_on_paparazzi_center

============================
More on the Paparazzi Center
============================

The Paparazzi Center is configured by two files : the aircrafts configuration file (a.k.a. "the set") and the control panel file.

Select the ones you use in the paparazzi center: select the *set* in the top right drop-down,
and the control panel in the top left drop-down of the *Operation* tab.


Set
---

The set, also called *conf* contains the configuration of each aircrafts (a.k.a. **AC**):

- **Name**
- **Id**: a uniq number within the set, in the range [1-255].
- **GUI color**
- **airframe**: Describes nearly all the configuration.
- **flight plan**
- **radio**: configuration of the RC channels
- **telemetry**: Describes which messages will be send to the ground and/or recorded on board.
- **settings**: values that can be changed during the flight.


Make your own set by creating a new file with this simple content in *conf/userconf/*, and selecting it in the paparazzi center:

.. code-block:: xml

    <conf>
    </conf>

Tools
-----

The *Tools* in the Paparazzi Center come from the ``conf/tools`` directory. Each xml file produce a new entry in the *Add tool* menu. You can add you own tools by creating a new xml file in this directory, and restarting the Paparazzi Center.
All tools and their options are listed in :doc:`tools`.

There are many tools that you will probably never use. You can remove these from the menu by adding their name to the ``blacklisted`` file.

A tool file holds one ``program`` element:

.. code-block:: xml

    <program name="My tool" command="sw/tools/my_tool.py" icon="my_icon.svg">
      <arg flag="--ac" constant="@AIRCRAFT"/>
      <arg flag="--id" constant="@AC_ID"/>
      <arg flag="-v"/>
    </program>

- ``name``: name of the tool, as shown in the menu and used by the sessions.
- ``command``: the executable, relative to ``$PAPARAZZI_SRC``. Start it with ``$`` to use a program from the ``PATH`` (e.g. ``$echo``).
- ``icon`` (optional): icon file, from ``data/pictures/tools_icons``.
- ``shell`` (optional, default ``false``): if ``true``, the command line is run by ``bash -c``, so pipes, redirections and variables work.
  The arguments are then taken as raw shell text: quote them as you would in a terminal.
- ``arg``: an argument, made of a ``flag`` and/or a ``constant`` value. In ``constant``, ``@AIRCRAFT`` and ``@AC_ID``
  are replaced by the name and id of the selected aircraft.


Sessions & Control panel
------------------------

The *control panel* contains the sessions. A session is a set of programs with their arguments.

Once all the needed tools are started, either by launching a session or by starting them individually,
you can save them as a session (hamburger button)

A session is saved in the control panel file, with one ``program`` element per program:

.. code-block:: xml

    <session name="Simulation">
      <program name="Simulator">
        <arg flag="-a" constant="@AIRCRAFT"/>
        <arg flag="-b" constant="127.255.255.255"/>
      </program>
      <program name="My script" command_line="/home/user/my_script.sh --verbose"/>
    </session>

- A program that was not edited is saved as defined by its tool or session, ``@AIRCRAFT`` and ``@AC_ID`` included,
  so the session works for any aircraft.
- A program whose command line was edited is saved with its arguments, if it still starts with the tool executable.
  The values are then those of the aircraft it was run for.
- If the executable itself was changed, the whole command line is saved in the ``command_line`` attribute and is run as is,
  in place of the tool command and arguments.

.. note::

    An older Paparazzi Center does not know ``command_line``: it runs such a program as its tool, without arguments.

To define a new session, go to the *Operation* tab, start all the tools you want

.. warning::

    This file used to hold the programs accessible in the *Tools* menu. This is now only supported for backward compatibility


