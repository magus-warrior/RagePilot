@0xb0f9ec11de22b5dd;
# Read-only wire projection of pfeiferj/openpilot-mapd v1.10.0 offline.capnp.
# Directional limits use the stored point order.
struct Point {
  lat @0 :Float64;
  lon @1 :Float64;
}
struct Road {
  label @0 :Text;
  reference @1 :Text;
  limit @2 :Float64;
  south @3 :Float64;
  west @4 :Float64;
  north @5 :Float64;
  east @6 :Float64;
  points @7 :List(Point);
  lanes @8 :UInt8;
  advisory @9 :Float64;
  hazard @10 :Text;
  oneWay @11 :Bool;
  forward @12 :Float64;
  backward @13 :Float64;
}
struct Tile {
  south @0 :Float64;
  west @1 :Float64;
  north @2 :Float64;
  east @3 :Float64;
  roads @4 :List(Road);
}
