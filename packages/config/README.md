# @ningy/physics-config

Typed parameter schemas, inherited overrides, atomic transactions and portable configuration snapshots.

ParameterRegistry registers qualified module schemas and metadata. ConfigurationStore resolves named engine, preset, world, system, group and object layers. A multi-scope transaction settles at its strongest update policy. Independent requests can pass a pending restart. Resource rebuild hooks prepare, commit and roll back as a unit. Snapshots preserve applied overrides, desired overrides and queued work. UnitSystem converts length/mass/time dimensions between host units and SI.
