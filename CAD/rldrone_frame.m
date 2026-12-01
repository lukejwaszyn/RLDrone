% RLDrone simple frame: parametric generator, rev G (long faceted fuselage, no legs).
% Rev G follows Luke's long-body reference: a narrow 80 mm hull, ~230 mm long,
% faceted nose and tail, flared shoulders where the arms come out of the sides.
% Nothing rides above the deck, so the whole body sits under the prop plane.
%   hull  : one print. Belly (40 mm) holds, nose to tail: Pi 5 (ports face the
%           nose window), battery lengthwise at the CG (loads from below through a
%           bolt-on door; leads exit forward and curl up to the ESC), ESP32 + nRF24
%           raised on ledges (jumpers hang below them), SMA out the tail.
%           Arm roots rest on 8 bolt columns inside filleted shoulder fairings.
%   deck  : the lid. ESC and UBEC hang from its underside (ESC at the center),
%           tie-down arches for the harness, MPU-6050 on top at the exact center.
%   hatch : small faceted cover over the MPU (the dorsal panel).
%   door  : battery door, 2 x M3 into floor bosses; lands flush with the belly.
% Arms are unchanged from rev C (clamp holes r = 48 / 66, 45 deg diagonals).
% Rev C (the last printed frame: plates + legs) is in archive/; D..F were dropped.
%
% Every part prints flat with no supports. A part is a set of closed shells
% that only touch each other (never overlap), so any slicer reads it as one
% solid. Faceted walls are 0.5 mm stacked slabs; overhangs are 45 deg or less.
%
% Run:  cd to this folder, then  rldrone_frame
% Out:  stl/*.stl (print parts + assembly preview), render_*.png, report.
%
% Units: mm. Frame axes: +y forward (nose), +x right, +z up. X layout, arms on diagonals.

clear; close all;
P = params();

parts.hull  = hull(P);
parts.deck  = deck(P);
parts.hatch = hatch(P);
parts.door  = door(P);
parts.arm   = arm(P);

if ~isfolder('stl'), mkdir('stl'); end
names = fieldnames(parts);
fprintf('\n%-14s %5s %14s %18s\n', 'part', 'qty', 'solid g each', 'bbox mm');
total = 0;
for i = 1:numel(names)
    S = parts.(names{i});
    vols = arrayfun(@(s) signed_volume(s.V, s.F), S);
    assert(all(vols > 0), 'shell with inward normals in %s', names{i});
    [V, F] = merge(S);
    stlwrite(triangulation(F, V), fullfile('stl', [names{i} '.stl']), 'binary');
    g = sum(vols) / 1000 * P.rho;
    q = P.qty.(names{i});
    total = total + q * g;
    fprintf('%-14s %5d %14.1f %6.0f x %3.0f x %3.0f\n', names{i}, q, g, max(V) - min(V));
end
fprintf('frame solid mass (100%% fill, arms incl.): %.0f g\n', total);

% Print 7 (overnight): hull floor down + battery door + MPU hatch (roof down) in the strip beside it.
print_layout(parts, {'hull', 90, [128 180], 'center', false; 'door', 90, [68 52], 'center', false; ...
    'hatch', 0, [172 52], 'center', true}, 'print7.stl');
% Print 8: deck alone, top down so the hanging bosses and pegs grow up.
print_layout(parts, {'deck', 90, [128 128], 'center', true}, 'print8.stl');

[Va, Fa, Ca] = assembly(P, parts);
stlwrite(triangulation(Fa, Va), fullfile('stl', 'assembly_preview.stl'), 'binary');
report(P);
render(Va, Fa, Ca, P);

% ---------------------------------------------------------------- parameters
function P = params()
P.R_motor   = 200;    % motor axis distance from center (400 mm diagonal)
P.prop_d    = 254;    % 10 inch prop
P.plate_t   = 3;      % floor and deck thickness
P.gap       = 20;     % arm root height = band between the arm floor and the deck
P.bay       = 40;     % belly depth under the arm roots
P.wall      = 2;
P.dz        = 0.5;    % slab height on faceted zones

% hull plan: right half of the core outline (mirrored), nose at +y
P.core      = [28 141; 40 121; 40 -84; 30 -102];
P.chamfer   = [8 8];  % bottom edge chamfer: height, inset at z = 0
P.lean      = [6 4];  % top of the band leans in: height, inset at the deck
P.pad       = [34 76 18 5 6];  % shoulder fairing per arm: r0, r1, width, corner round, fillet to the core
P.flare     = 26;     % shoulders grow out of the core at 45 deg over this height
P.notch_clr = 0.3;
P.wire_cut  = [7 8];

P.root_r    = [34 70];
P.root_w    = 16;
P.beam_x    = [70 181];
P.beam_mid  = 166;
P.beam_wh   = [16 20; 11 9; 14 4];
P.sec_n     = 3;
P.pad_r     = 19;
P.pad_steps = [19 0 1.0; 19 1.0 3.2; 18.6 3.2 3.6; 17.9 3.6 4.0];
P.pad_t     = 4;
P.mot_cbore = [6.4 1.0];
P.mot_slot  = [7.6 9.9];
P.mot_slot_w= 3.3;
P.mot_center= 9;
P.motor     = [27.8 38];

P.clamp_r   = [48 66];
P.col       = [5 5];     % bolt column radius; nylock hex trap depth at the column top
P.nut_af    = 5.9;       % M3 nylock across flats + clearance
P.m3        = 3.4;
P.m3_pilot  = 2.6;
P.m25_pilot = 2.6;      % G3: 2.4 printed too tight for the M2.5 Pi screws
P.m25_lead  = [3.2 1];   % lead-in counterbore at the post tops: diameter, depth

% Pi 5 in the nose, long side along y, USB/RJ45 end forward
P.pi_pat    = [58 49];
P.pi_edge   = 3.5;
P.pi_board  = [85 56];
P.pi_ports  = +1;
P.pi_c      = [0 90.5];
P.pi_post   = [7 6];
P.pi_top    = 16;
P.nose_win  = [10 32 22];   % z0, z1 above the floor bottom, half-width (pointed top)
P.vents     = [12 30 3 85 93 101 109 117];   % side vents: z0 z1 width, y centers

% battery lengthwise at the CG, loads from below; leads exit the front end
P.batt      = [35.5 70 36.5];   % x, y, z as mounted
P.batt_c    = [0 0];
P.batt_clr  = 1;
P.lead_room = 10;           % forward of the battery for the leads to curl up (inside the opening)
P.door_t    = 2;            % door plate thickness = rebate depth in the floor
P.rebate    = 8;            % rebate lip width around the opening (x), 4 (y)
P.door_scr  = zeros(0, 2);  % no door screws: the battery strap holds the door
P.strap     = [22 3.5 34];  % side-wall strap slots: width (y), height, bottom above the floor bottom
P.door_stop = [10 17 2 12]; % stop ribs on the door, ahead of the battery: |x| from-to, thickness, height

% deck underside: ESC (center) and UBEC (forward) hang here
P.esc_pat   = 30.5;
P.esc_boss  = [7 10];       % boss diameter, drop below the deck
P.esc_h     = 6;
P.ubec      = [21 43 8];    % x, y, z as mounted (along y)
P.ubec_c    = [0 -52];
P.imu       = [21.2 16.4];
P.imu_hdr   = 1.3;
P.imu_win   = [24 6];
P.hatch     = [34 56 7 3];  % x, y, height, top chamfer
P.hatch_scr = [0 23; 0 -23];   % press-fit pegs (3.0) into deck holes (3.3)
P.lid_screw = [0 130; 0 -95];   % deck pegs into corbel bosses (8 clamp bolts hold the shoulders)
P.peg       = [4 4.3 6];        % peg diameter, boss hole, peg length
P.corbel    = 9;              % bosses start this far below the arm floor  % corbel bosses in the band
P.arch      = [-28 0 0; 28 0 0; 0 -86 90; 0 30 90];   % deck-underside arches [x y tunnel-angle]
P.arch_dim  = [4.5 2.5 2.2 1.6 5];

% boards in the rear belly: z = PCB bottom above the floor top
B.esp  = struct('size', [29 52], 'c', [-11 -65], 'z', 28, ...
                'ledges', [-9 9 22.5 26.5; -9 9 -26.5 -22.5]);     % pin rows run along y
B.nrf  = struct('size', [15.5 41], 'c', [17 -76], 'z', 27, ...
                'ledges', [-8 -5.5 14.5 21; 5.5 8 14.5 21; -8 8 -21 -16]);  % header at +y, SMA at -y
B.clr = 0.5; B.lip = 2; B.post = 6; B.lip_h = 2.5;
P.boards = B;
P.sma    = [13 25.5 13];  % tail antenna window: width, bottom above the floor top, height
                          % (G3: 8 wide was too small for the 9.2 mm SMA nut / antenna base)

P.rho = 1.24;  P.n = 64;
P.qty = struct('hull', 1, 'deck', 1, 'hatch', 1, 'door', 1, 'arm', 4);
end

% -------------------------------------------------------------------- parts
function [za, zl] = levels(P)
za = P.plate_t + P.bay; zl = za + P.gap;
end

function c = core_poly(P)
h = P.core; pts = [h; flipud(-h(:,1)) flipud(h(:,2))];
c = polyshape(pts(:,1), pts(:,2));
end

function K = pads(P)
% band-level outline: core + 4 rounded shoulder fairings, concave joins filleted
K = core_poly(P); p = P.pad;
for a = 45:90:315
    K = union(K, rotate(rrect([(p(1) + p(2))/2 0], [p(2) - p(1), p(3)] + 2*p(4), p(4)), a, [0 0]));
end
K = polybuffer(polybuffer(K, p(5), 'JointType', 'round'), -p(5), 'JointType', 'round');
end

function o = hull_outline(P, z)
[za, zl] = levels(P);
c = core_poly(P);
if z < P.chamfer(1), c = polybuffer(c, -(P.chamfer(1) - z) * P.chamfer(2) / P.chamfer(1), 'JointType', 'miter'); end
g = z - (za - P.flare);
if g >= P.flare, o = union(c, pads(P));
elseif g > 0, o = union(c, intersect(pads(P), polybuffer(c, g, 'JointType', 'round')));   % 45 deg growth
else, o = c;
end
if z > zl - P.lean(1)
    o = polybuffer(o, -(z - (zl - P.lean(1))) * P.lean(2) / P.lean(1), 'JointType', 'miter');
end
end

function [op, rb] = batt_opening(P)
b = P.batt; c = P.batt_clr;
y0 = P.batt_c(2) - b(2)/2 - c; y1 = P.batt_c(2) + b(2)/2 + c + P.lead_room;
op = rrect([0 (y0 + y1)/2], [b(1) + 2*c, y1 - y0], 2);
rb = rrect([0 (y0 + y1)/2], [b(1) + 2*c + 2*P.rebate, y1 - y0 + P.rebate], 3);
end

function cc = cols(P)
cc = zeros(0, 2);
for a = 45:90:315, for r = P.clamp_r, cc(end+1, :) = r * [cosd(a) sind(a)]; end, end %#ok<AGROW>
end

function S = hull(P)
t = P.plate_t; [za, zl] = levels(P); B = P.boards;
cc = cols(P); colp = polyshape(); pil = polyshape();
for k = 1:8
    colp = union(colp, circ(cc(k,:), P.col(1), P.n));
    pil  = union(pil,  circ(cc(k,:), P.m3/2, P.n));
end
trap = polyshape();
for k = 1:8, trap = union(trap, hexagon(cc(k,:), P.nut_af, 45)); end
lb = polyshape(); lp = polyshape();
for k = 1:size(P.lid_screw, 1)
    lb = union(lb, circ(P.lid_screw(k,:), 4, P.n));
    lp = union(lp, circ(P.lid_screw(k,:), P.peg(2)/2, P.n));
end
pc = pi_holes(P) + P.pi_c; post = polyshape(); ppil = polyshape(); plead = polyshape();
for k = 1:4
    post = union(post, circ(pc(k,:), P.pi_post(1)/2, P.n));
    ppil = union(ppil, circ(pc(k,:), P.m25_pilot/2, P.n));
    plead = union(plead, circ(pc(k,:), P.m25_lead(1)/2, P.n));
end
[op, rb] = batt_opening(P); dboss = polyshape(); dpil = polyshape();
for k = 1:size(P.door_scr, 1)
    dboss = union(dboss, circ(P.door_scr(k,:), P.door_boss(1)/2, P.n));
    dpil  = union(dpil,  circ(P.door_scr(k,:), P.m3_pilot/2, P.n));
end
ledge = polyshape(); lips = polyshape();
for bd = [B.esp B.nrf]
    for k = 1:size(bd.ledges, 1)
        L = bd.ledges(k,:);
        ledge = union(ledge, polyshape(bd.c(1) + L([1 2 2 1]), bd.c(2) + L([3 3 4 4])));
    end
    lips = union(lips, corner_posts(bd.c, bd.size, B));
end
v = P.vents; vents = polyshape();
for y = v(4:end), vents = union(vents, rrect([0 y], [120 v(3)], v(3)/2 - 0.01)); end
vents = subtract(vents, rrect([0 0], [64 400], 0));
sma = rrect([B.nrf.c(1) min(P.core(:,2)) - 0.5], [P.sma(1) 5], 1);   % wall only, keeps the nRF lips
ko = arm_keepout(P, P.notch_clr);
zs = unique([0:P.dz:P.chamfer(1), za - P.flare:P.dz:za, zl - P.lean(1):P.dz:zl, t, P.door_t, ...
    P.strap(3), P.strap(3) + P.strap(2), t + P.pi_post(2), t + P.pi_post(2) - P.m25_lead(2), za - P.col(2), za - P.corbel:1:za, ...
    t + B.esp.z, t + B.nrf.z, t + B.esp.z + B.lip_h, t + B.nrf.z + B.lip_h, P.nose_win(1):1:P.nose_win(2), ...
    v(1:2), t + P.sma(2), t + P.sma(2) + P.sma(3), zl - P.wire_cut(2)]);
zs = zs(zs >= 0 & zs <= zl);
S = struct('V', {}, 'F', {});
for i = 1:numel(zs) - 1
    zm = (zs(i) + zs(i+1)) / 2;
    o = hull_outline(P, zm);
    if zm < t
        a = o;
        if zm < P.door_t, a = subtract(a, rb); else, a = subtract(a, op); end
        a = subtract(a, dpil);
    else
        in = polybuffer(o, -P.wall, 'JointType', 'miter');
        ring = subtract(o, in);
        a = ring;
        if zm < za, a = union(a, intersect(colp, o)); end
        if zm > za - P.corbel                            % deck-screw bosses grow out of the wall at 45 deg
            a = union(a, intersect(intersect(lb, o), polybuffer(ring, zm - (za - P.corbel), 'JointType', 'round')));
        end
        if zm < t + P.pi_post(2), a = union(a, post); end
        for bd = [B.esp B.nrf]
            box = rrect(bd.c, bd.size + 20, 1);
            if zm < t + bd.z, a = union(a, intersect(intersect(ledge, box), in)); end
            if zm < t + bd.z + B.lip_h, a = union(a, intersect(intersect(lips, box), in)); end
        end
        cut = polyshape();
        if zm > za, cut = union(cut, ko); end
        if zm > zl - P.wire_cut(2), cut = union(cut, wire_notches(P)); end
        if zm < za, cut = union(cut, pil); end
        if zm > za - P.col(2) && zm < za, cut = union(cut, trap); end
        if zm > zl - P.peg(3) - 1, cut = union(cut, lp); end
        if zm > P.strap(3) && zm < P.strap(3) + P.strap(2)
            cut = union(cut, subtract(rrect([0 0], [200 P.strap(1)], 1), rrect([0 0], [64 100], 0)));   % side walls only
        end
        if zm < t + P.pi_post(2), cut = union(cut, ppil); end
        if zm < t + P.pi_post(2) && zm > t + P.pi_post(2) - P.m25_lead(2), cut = union(cut, plead); end
        if zm > P.nose_win(1) && zm < P.nose_win(2)
            w = min(P.nose_win(3), P.nose_win(2) - zm);   % pointed top (45 deg), prints without support
            cut = union(cut, polyshape(w * [-1 1 1 -1], max(P.core(:,2)) + [-20 -20 20 20]));
        end
        if zm > v(1) && zm < v(2), cut = union(cut, vents); end
        if zm > t + P.sma(2) && zm < t + P.sma(2) + P.sma(3), cut = union(cut, sma); end
        a = subtract(a, cut);
    end
    if area(a) > 0, S = [S, shell_layer(a, [zs(i) zs(i+1)])]; end %#ok<AGROW>
end
end

function H = wire_notches(P)
% motor-lead slots beside each arm root, open at the top (the deck roofs them).
% Mirror-symmetric: each slot is on the arm's nose side (front arms) or tail side
% (rear arms). G1 put them all on the same rotational side, so the front-left and
% rear-right slots landed on the core-wall fillet and were choked to 0..4 mm.
H = polyshape(); hw = P.root_w/2 + P.notch_clr; w = P.wire_cut(1);
for a = 45:90:315
    s = 1 - 2*mod((a - 45)/90, 2);          % +1 at 45 / 225, -1 at 135 / 315
    y = s * [hw hw hw + w hw + w];
    H = union(H, rotate(polyshape([60 95 95 60], y), a, [0 0]));
end
end

function [posts, bridge] = arches(P)
d = P.arch_dim; posts = polyshape(); bridge = polyshape();
for k = 1:size(P.arch, 1)
    c = P.arch(k, 1:2); a = P.arch(k, 3); half = d(1)/2 + d(2);
    p = union(polyshape([d(1)/2 half half d(1)/2], d(5)/2 * [-1 -1 1 1]), ...
              polyshape(-[d(1)/2 half half d(1)/2], d(5)/2 * [-1 -1 1 1]));
    br = polyshape([-half half half -half], d(5)/2 * [-1 -1 1 1]);
    posts  = union(posts,  translate(rotate(p,  a + 90, [0 0]), c));
    bridge = union(bridge, translate(rotate(br, a + 90, [0 0]), c));
end
end

function S = deck(P)
% the lid; z = 0 is its underside. Hanging features go to negative z.
t = P.plate_t; [~, zl] = levels(P);
o = hull_outline(P, zl);
holes = polyshape();
cc = cols(P);
for k = 1:8, holes = union(holes, circ(cc(k,:), P.m3/2, P.n)); end
for k = 1:size(P.hatch_scr, 1), holes = union(holes, circ(P.hatch_scr(k,:), 3.3/2, P.n)); end
holes = union(holes, rrect([0, P.imu(2)/2 - P.imu_hdr], P.imu_win, 1.5));
S = [shell_layer(subtract(o, holes), [0 t/2]), ...
     shell_layer(subtract(polybuffer(o, -t/2, 'JointType', 'miter'), holes), [t/2 t])];   % chamfered top edge
h = P.esc_pat / 2; c = [h h; -h h; -h -h; h -h]; boss = polyshape(); pil = polyshape();
for k = 1:4
    boss = union(boss, circ(c(k,:), P.esc_boss(1)/2, P.n));
    pil  = union(pil,  circ(c(k,:), P.m3_pilot/2, P.n));
end
S = [S, shell_layer(subtract(boss, pil), [-P.esc_boss(2) 0])];
pg = polyshape();
for k = 1:size(P.lid_screw, 1), pg = union(pg, circ(P.lid_screw(k,:), P.peg(1)/2, P.n)); end
S = [S, shell_layer(pg, [-P.peg(3) 0])];
[ap, ab] = arches(P); d = P.arch_dim;
S = [S, shell_layer(ap, [-d(3) 0]), shell_layer(ab, [-d(3) - d(4), -d(3)])];
end

function S = door(P)
% battery door: flat plate in the floor rebate; stop ribs keep the battery back
[~, rb] = batt_opening(P);
d = polybuffer(rb, -0.25, 'JointType', 'round'); h = polyshape();
for k = 1:size(P.door_scr, 1), h = union(h, circ(P.door_scr(k,:), P.m3/2, P.n)); end
S = shell_layer(subtract(d, h), [0 P.door_t]);
st = P.door_stop; yb = P.batt_c(2) + P.batt(2)/2 + P.batt_clr;
rib = union(polyshape(st([1 2 2 1]), yb + [0 0 st(3) st(3)]), polyshape(-st([1 2 2 1]), yb + [0 0 st(3) st(3)]));
S = [S, shell_layer(rib, [P.door_t, P.door_t + st(4)])];
end

function S = hatch(P)
% faceted cover over the MPU; z = 0 sits on the deck. Pocket underneath, 2 pegs press into the deck.
h = P.hatch; pocket = rrect([0 0], P.imu + [4 4], 1.5);
zs = unique([0:P.dz:h(3), 5, h(3) - h(4)]);
S = struct('V', {}, 'F', {});
for i = 1:numel(zs) - 1
    zm = (zs(i) + zs(i+1)) / 2;
    d = h(4) * max(0, zm - (h(3) - h(4))) / h(4);
    a = rrect([0 0], h(1:2) - 2*d, max(1, 8 - d));
    if zm < 5, a = subtract(a, pocket); end
    S = [S, shell_layer(a, [zs(i) zs(i+1)])]; %#ok<AGROW>
end
pg = polyshape();
for k = 1:size(P.hatch_scr, 1), pg = union(pg, circ(P.hatch_scr(k,:), 1.5, 32)); end
S = [S, shell_layer(pg, [-P.plate_t 0])];
end

% ---------------------------------------------------------------------- arm
function S = arm(P)
root = polyshape(P.root_r([1 2 2 1]), P.root_w/2 * [-1 -1 1 1]);
clamp = union(circ([P.clamp_r(1) 0], P.m3/2, P.n), circ([P.clamp_r(2) 0], P.m3/2, P.n));
S = shell_layer(subtract(root, clamp), [0 P.gap]);
xs = linspace(P.beam_x(1), P.beam_x(2), 112);
S = [S, loft_x(xs, @(x) dsection(beam_wh(P, x), P.sec_n))];
mot = circ([P.R_motor 0], P.mot_center/2, P.n);
cb  = mot;
for a = 0:90:270
    u = [cosd(a) sind(a)];
    ends = [[P.R_motor 0] + P.mot_slot(1)*u; [P.R_motor 0] + P.mot_slot(2)*u];
    mot = union(mot, slot(ends(1,:), ends(2,:), P.mot_slot_w));
    cb  = union(cb,  slot(ends(1,:), ends(2,:), P.mot_cbore(1)));
end
we = beam_wh(P, P.beam_x(2)); we = we(1);
strip = polyshape([P.beam_x(2) P.R_motor P.R_motor P.beam_x(2)], we/2 * [-1 -1 1 1]);
for k = 1:size(P.pad_steps, 1)
    pad = union(circ([P.R_motor 0], P.pad_steps(k,1), 128), strip);
    cut = mot;
    if P.pad_steps(k, 3) <= P.mot_cbore(2), cut = cb; end
    S = [S, shell_layer(subtract(pad, cut), P.pad_steps(k, 2:3))]; %#ok<AGROW>
end
end

function wh = beam_wh(P, x)
T = P.beam_wh;
if x <= P.beam_mid
    s = smooth01((x - P.beam_x(1)) / (P.beam_mid - P.beam_x(1)));
    wh = T(1,:) + s * (T(2,:) - T(1,:));
else
    s = smooth01((x - P.beam_mid) / (P.beam_x(2) - P.beam_mid));
    wh = T(2,:) + s * (T(3,:) - T(2,:));
end
end

% ---------------------------------------------------------------- 2D helpers
function [half, sag] = side_of(P, a)
k = 1 + mod(round(a / 90), 2);
half = P.plate(k) / 2; sag = P.sag(k);
end

function p = plate_outline(P)
p = rrect([0 0], P.plate, P.plate_rc);
for a = 0:90:270
    [half, sag] = side_of(P, a);
    if sag <= 0, continue; end
    Rc = (P.chord^2 / 4 + sag^2) / (2 * sag);
    u = [cosd(a) sind(a)];
    p = subtract(p, circ(u * (half + Rc - sag), Rc, 1440));
end
r = P.fillet;
p = polybuffer(polybuffer(p, r, 'JointType', 'round'), -r, 'JointType', 'round');
p = polybuffer(polybuffer(p, -r, 'JointType', 'round'), r, 'JointType', 'round');
end

function K = arm_keepout(P, margin)
% plan footprint of the arm roots and beams inside the body
K = polyshape();
hw = P.root_w/2 + margin;
for a = 45:90:315
    r = polyshape([P.root_r(1) - margin, 120, 120, P.root_r(1) - margin], hw * [-1 -1 1 1]);
    K = union(K, rotate(r, a, [0 0]));
end
end

function H = clamp_holes(P)
H = polyshape();
for a = 45:90:315
    for r = P.clamp_r
        H = union(H, circ(r * [cosd(a) sind(a)], P.m3/2, P.n));
    end
end
end

function p = hexagon(c, af, a)
t = (0:5)' * 60 + 30 + a; R = af / sqrt(3);
p = polyshape(c(1) + R*cosd(t), c(2) + R*sind(t));
end

function p = circ(c, r, n)
t = (0:n-1)' * 2*pi/n;
p = polyshape(c(1) + r*cos(t), c(2) + r*sin(t));
end

function yz = dsection(wh, n)
w = wh(1); h = wh(2);
t = linspace(0, pi, 41)';
y = (w/2) * sign(cos(t)) .* abs(cos(t)).^(2/n);
z = h * abs(sin(t)).^(2/n);
yb = linspace(-w/2, w/2, 11)';
yz = [y z; yb(2:end-1) zeros(9, 1)];
end

function p = rrect(c, wh, r)
w = wh(1)/2 - r; h = wh(2)/2 - r;
p = polybuffer(polyshape(c(1) + [-w w w -w], c(2) + [-h -h h h]), r, 'JointType', 'round');
end

function p = slot(a, b, w)
p = polybuffer([a; b], 'lines', w/2, 'JointType', 'round');
end

function s = smooth01(u)
u = min(max(u, 0), 1);
s = u.^2 .* (3 - 2*u);
end

% ------------------------------------------------------------------- meshing
function s = shell(V, F)
s = struct('V', V, 'F', F);
end

function s = shell_layer(shape, z)
[V, F] = prism(shape, z);
s = shell(V, F);
end

function [V, F] = merge(S)
V = zeros(0, 3); F = zeros(0, 3);
for i = 1:numel(S)
    F = [F; S(i).F + size(V, 1)]; %#ok<AGROW>
    V = [V; S(i).V];              %#ok<AGROW>
end
end

function v = signed_volume(V, F)
a = V(F(:,1),:); b = V(F(:,2),:); c = V(F(:,3),:);
v = sum(dot(a, cross(b, c, 2), 2)) / 6;
end

function s = loft_x(xs, sec)
M = size(sec(xs(1)), 1); K = numel(xs);
V = zeros(K*M + 2, 3);
for i = 1:K
    V((i-1)*M + (1:M), :) = [repmat(xs(i), M, 1) sec(xs(i))];
end
j0 = (1:M)'; j1 = circshift(j0, -1);
F = zeros(0, 3);
for i = 1:K-1
    a = (i-1)*M; b = i*M;
    F = [F; a+j0 a+j1 b+j1; a+j0 b+j1 b+j0]; %#ok<AGROW>
end
c1 = K*M + 1; c2 = K*M + 2;
V(c1,:) = mean(V(1:M,:), 1);
V(c2,:) = mean(V((K-1)*M + (1:M),:), 1);
e = (K-1)*M;
F = [F; repmat(c1, M, 1) j1 j0; repmat(c2, M, 1) e+j0 e+j1];
s = shell(V, F);
end

function [V, F] = prism(p, z)
% closed, outward-oriented prism of a polyshape between z(1) and z(2)
T = triangulation(p);
P2 = T.Points; C = T.ConnectivityList;
a = P2(C(:,2),:) - P2(C(:,1),:); b = P2(C(:,3),:) - P2(C(:,1),:);
flip = (a(:,1).*b(:,2) - a(:,2).*b(:,1)) < 0;
C(flip, :) = C(flip, [1 3 2]);
n = size(P2, 1);
V = [P2 repmat(z(1), n, 1); P2 repmat(z(2), n, 1)];
F = [C(:, [1 3 2]); C + n];
for k = 1:p.NumRegions + p.NumHoles
    [x, y] = boundary(p, k);
    ok = ~isnan(x); x = x(ok); y = y(ok);
    if numel(x) > 1 && x(1) == x(end) && y(1) == y(end), x(end) = []; y(end) = []; end
    sa = sum(x .* circshift(y, -1) - circshift(x, -1) .* y) / 2;
    if xor(ishole(p, k), sa < 0)
        x = flipud(x); y = flipud(y);
    end
    m = numel(x); base = size(V, 1);
    V = [V; x y repmat(z(1), m, 1); x y repmat(z(2), m, 1)]; %#ok<AGROW>
    i0 = (1:m)'; i1 = circshift(i0, -1);
    F = [F; base + [i0 i1 i1 + m]; base + [i0 i1 + m i0 + m]]; %#ok<AGROW>
end
end

% ---------------------------------------------------------------- bed layout
function print_layout(parts, L, fname)
% Parts on one 256 x 256 Bambu P2S bed. Each row: {part, rotation deg, xy, mode, flip};
% flip = true turns the part over (180 deg about x) so it prints roof-down.
V = zeros(0, 3); F = zeros(0, 3);
for i = 1:size(L, 1)
    [v, f] = merge(parts.(L{i,1}));
    if L{i,5}
        v = v * diag([1 -1 -1]);      % proper rotation: keeps the face winding
        v(:,3) = v(:,3) - min(v(:,3));
    end
    a = L{i,2};
    R = [cosd(a) -sind(a) 0; sind(a) cosd(a) 0; 0 0 1];
    v = v * R';
    if strcmp(L{i,4}, 'center'), v(:,1:2) = v(:,1:2) - (min(v(:,1:2)) + max(v(:,1:2))) / 2; end
    v = v + [L{i,3} 0];
    [~, base] = fileparts(fname);
    stlwrite(triangulation(f, v), fullfile('stl', sprintf('%s_%s.stl', base, L{i,1})), 'binary');   % per-object for the slicer
    F = [F; f + size(V, 1)]; V = [V; v]; %#ok<AGROW>
end
lo = min(V(:,1:2)); hi = max(V(:,1:2));
assert(all(lo >= 3) && all(hi <= 253), 'layout leaves the 256 mm bed');
stlwrite(triangulation(F, V), fullfile('stl', fname), 'binary');
fprintf('%s: %d parts, footprint x %.0f..%.0f, y %.0f..%.0f mm, height %.0f mm\n', ...
    fname, size(L, 1), lo(1), hi(1), lo(2), hi(2), max(V(:,3)));
end

function d = polydist(p, q)
% distance from point q to the boundary edges of polyshape p
d = inf;
for k = 1:p.NumRegions + p.NumHoles
    [x, y] = boundary(p, k); ok = ~isnan(x); x = x(ok); y = y(ok);
    A = [x(1:end-1) y(1:end-1)]; Bv = [x(2:end) y(2:end)]; e = Bv - A;
    u = min(max(sum((q - A) .* e, 2) ./ max(sum(e.^2, 2), eps), 0), 1);
    d = min(d, min(vecnorm(A + u .* e - q, 2, 2)));
end
end

function p = corner_posts(c, sz, B)
% L-shaped lips at the four corners of a board footprint
inner = rrect(c, sz + 2*B.clr, 0.5);
outer = rrect(c, sz + 2*(B.clr + B.lip), 1);
ring = subtract(outer, inner);
p = polyshape();
for sx = [-1 1]
    for sy = [-1 1]
        corner = c + [sx sy] .* (sz/2 + B.clr + B.lip);
        sq = polyshape(corner(1) - sx*[0 B.post B.post 0], corner(2) - sy*[0 0 B.post B.post]);
        p = union(p, intersect(ring, sq));
    end
end
end

function pc = pi_holes(P)
s  = P.pi_ports;
y1 = -s * (P.pi_board(1)/2 - P.pi_edge);
y2 = y1 + s * P.pi_pat(1);
x  = P.pi_pat(2) / 2;
pc = [x y1; -x y1; -x y2; x y2];
end


% ------------------------------------------------------------------ assembly
function [V, F, C] = assembly(P, parts)
% colors: 1 printed, 2 motor / ports, 3 battery, 4 Pi, 5 boards, 6 prop disc, 7 IMU, 8 deck + hatch
V = zeros(0,3); F = zeros(0,3); C = zeros(0,1);
    function add(v, f, c)
        F = [F; f + size(V,1)]; V = [V; v]; C = [C; repmat(c, size(f,1), 1)];
    end
t = P.plate_t; [za, ~] = levels(P); fl = -za + t;    % floor top, arm bottom = 0
[v, f] = merge(parts.hull);  add(v + [0 0 -za], f, 1);
[v, f] = merge(parts.deck);  add(v + [0 0 P.gap], f, 8);
[v, f] = merge(parts.hatch); add(v + [0 0 P.gap + t], f, 8);
[va, fa] = merge(parts.arm);
for ang = 45:90:315
    R = [cosd(ang) -sind(ang) 0; sind(ang) cosd(ang) 0; 0 0 1];
    add(va * R', fa, 1);
    mc = P.R_motor * [cosd(ang) sind(ang)];
    [v, f] = prism(circ(mc, P.motor(1)/2, P.n), [P.pad_t P.pad_t + P.motor(2)]); add(v, f, 2);
    [v, f] = prism(circ(mc, P.prop_d/2, 96), [P.pad_t + P.motor(2) - 4, P.pad_t + P.motor(2) - 3.7]); add(v, f, 6);
end
zb = -za + P.door_t;
[v, f] = prism(rrect(P.batt_c, P.batt(1:2), 2), [zb zb + P.batt(3)]); add(v, f, 3);
[v, f] = merge(parts.door); add(v + [0 0 -za], f, 8);
pz = fl + P.pi_post(2); s = P.pi_ports;
[v, f] = prism(rrect(P.pi_c, fliplr(P.pi_board), 3), [pz pz + 1.6]); add(v, f, 4);
[v, f] = prism(rrect(P.pi_c + [0 s*(P.pi_board(1)/2 - 9.5)], [53 23], 0.5), [pz + 1.6, pz + 1.6 + P.pi_top]); add(v, f, 2);
B = P.boards;
for b = [B.esp B.nrf]
    [v, f] = prism(rrect(b.c, b.size, 1), fl + b.z + [0 4.8]); add(v, f, 5);
end
ze = P.gap - P.esc_boss(2);
[v, f] = prism(rrect([0 0], [36 36], 2), [ze - P.esc_h, ze]); add(v, f, 5);
[v, f] = prism(rrect(P.ubec_c, P.ubec(1:2), 2), [P.gap - P.ubec(3), P.gap]); add(v, f, 5);
[v, f] = prism(rrect([0 0], P.imu, 1), P.gap + t + [1 3.6]); add(v, f, 7);
end

% ------------------------------------------------------------------- report
function report(P)
t = P.plate_t; [za, zl] = levels(P); B = P.boards;
inner = @(z) polybuffer(hull_outline(P, z), -P.wall, 'JointType', 'miter');
cc = cols(P); colp = polyshape();
for k = 1:8, colp = union(colp, circ(cc(k,:), P.col(1), P.n)); end
fits = @(fp, z) area(subtract(fp, inner(z))) < 1e-6 && area(intersect(fp, colp)) < 1e-6;
gapto = @(fp, z) min(polygap(fp, inner(z)), min(arrayfun(@(k) polydist(fp, cc(k,:)), 1:8)) - P.col(1));

adj = sqrt(2) * P.R_motor;
fprintf('\nadjacent motor spacing %.1f mm, prop tip gap %.1f mm\n', adj, adj - P.prop_d);
zp = P.pad_t + P.motor(2) - 4;
fprintf('prop plane %.0f mm above the arm floor; deck top %.0f (%.0f mm under it), hatch top %.0f at the center\n', ...
    zp, P.gap + t, zp - P.gap - t, P.gap + t + P.hatch(3));
o = hull_outline(P, 0); L = max(o.Vertices(:,2)) - min(o.Vertices(:,2));
fprintf('hull %.0f mm long, %.0f mm wide (%.0f at the shoulders), %.0f mm tall + %.0f deck + %.0f hatch\n', ...
    max(P.core(:,2)) - min(P.core(:,2)), 2*max(abs(P.core(:,1))), ...
    2*max(hull_outline(P, za + 1).Vertices(:,1)), zl, t, P.hatch(3));

% Pi in the nose
s = P.pi_ports; pz = t + P.pi_post(2);
pcb = rrect(P.pi_c, fliplr(P.pi_board), 3);
ports = rrect(P.pi_c + [0 s*(P.pi_board(1)/2 - 9.5)], [53 23], 0.5);
mn = inf;
for z = pz:0.5:pz + 1.6 + P.pi_top
    fp = pcb; if z > pz + 1.6, fp = ports; end
    assert(fits(fp, z), 'Pi hits the hull or a column at z = %.1f', z);
    mn = min(mn, gapto(fp, z));
end
ztop = pz + 1.6 + 16.5 + 6;
fprintf('Pi + ports fit the nose: min gap %.1f mm; header jumpers top out at %.1f (arm floor at %g)\n', mn, ztop, za);
assert(ztop < za - 3);
% battery
b = P.batt; zb = P.door_t;
bf = rrect(P.batt_c, b(1:2) + 2*P.batt_clr, 2); mn = inf;
for z = max(zb, P.plate_t + 0.5):1:zb + b(3)
    assert(fits(bf, z), 'battery hits the hull or a column at z = %.1f', z);
    mn = min(mn, gapto(bf, z));
end
fprintf('battery %gx%g lengthwise at the CG, leads forward (%g mm lead room): %.1f mm spare to wall/column; top %.1f (arm floor %g)\n', ...
    b(1:2), P.lead_room, mn, zb + b(3), za);
assert(zb + b(3) <= za);
% rear boards
for nm = {'esp', 'nrf'}
    bd = B.(nm{1}); z = t + bd.z;
    fp = rrect(bd.c, bd.size + 2*(B.clr + B.lip), 1);
    assert(fits(fp, z), '%s does not fit', nm{1});
    fprintf('%s %gx%g at (%g,%g), PCB %g mm above the floor: %.1f mm to wall/column\n', nm{1}, bd.size, bd.c, bd.z, gapto(fp, z));
end
assert(area(intersect(rrect(B.esp.c, B.esp.size + 2*(B.clr + B.lip), 1), rrect(B.nrf.c, B.nrf.size + 2*(B.clr + B.lip), 1))) < 1e-6, 'ESP32 and nRF lips overlap');
% band (hangs from the deck): ESC, UBEC, arches, nuts
K = arm_keepout(P, 0.5); zbnd = za + 2;
esc = rrect([0 0], [36 36], 2); ub = rrect(P.ubec_c, P.ubec(1:2), 2);
[ap, ab] = arches(P); ar = union(ap, ab);
for it = {esc, 'ESC'; ub, 'UBEC'; ar, 'arches'}'
    assert(area(intersect(it{1}, K)) < 1e-6 && area(subtract(it{1}, inner(zl - P.lean(1)))) < 1e-6, '%s hits an arm or wall', it{2});
end
assert(area(intersect(ar, union(esc, ub))) < 1e-6, 'arch hits the ESC or UBEC');
for k = 1:size(P.hatch_scr, 1)
    assert(area(intersect(circ(P.hatch_scr(k,:), 3.3, 32), union(esc, ub))) < 1e-6, 'hatch nut hits a board');
end
zimu = P.gap + t + 1 - 8.5; zesc = P.gap - P.esc_boss(2);
fprintf('ESC hangs %g mm under the deck; MPU header tips %.1f mm above the ESC top\n', P.esc_boss(2), zimu - zesc);
fprintf('UBEC hangs under the deck at (%g,%g), clear of the arm roots; %d harness arches under the deck\n', P.ubec_c, size(P.arch, 1));
fprintf('MPU-6050 on the deck at (0,0): exact CG, under the hatch\n');
grip = t + P.gap;
fprintf('hardware (only what rev C used):\n  8 x M3 x 30 clamp bolts, heads on the deck, nylocks captive in the column tops (grip %g + nut 4 -> %g mm spare)\n', grip, 30 - grip - 4);
zs0 = P.strap(3); zb_top = P.door_t + P.batt(3);
assert(zs0 > zb_top && zs0 + P.strap(2) < za, 'strap slots must sit between the battery top and the arm floor');
loop = 2*(2*max(abs(P.core(:,1)))) + 2*(zs0 + P.strap(2)/2);
fprintf('  battery door: your battery strap, under the door, up both sides, through the wall slots, over the battery\n');
fprintf('    loop ~%.0f mm + buckle overlap -> a 300 mm strap fits; slots %gx%g at %.1f..%.1f mm, battery top %.1f\n', loop, P.strap(1:2), zs0, zs0 + P.strap(2), zb_top);
fprintf('  deck: %d press-fit pegs at the nose/tail (%g mm into %g mm holes)\n', size(P.lid_screw, 1), P.peg(1), P.peg(2));
fprintf('  ESC: the same 4 screws as rev C into the deck bosses; Pi: the same 4 x M2.5; hatch: press-fit pegs\n');
fprintf('arm clamp holes unchanged at r = %g and %g mm -> the printed arms bolt in\n', P.clamp_r);
end

function g = polygap(a, b)
g = inf;
for k = 1:size(a.Vertices, 1)
    q = a.Vertices(k,:); if any(isnan(q)), continue; end
    g = min(g, polydist(b, q));
end
end

function render(V, F, C, P)
cols8 = [0.80 0.82 0.85; 0.25 0.25 0.28; 0.95 0.75 0.20; 0.10 0.55 0.25; 0.20 0.35 0.75; 0.6 0.7 0.9; 0.85 0.15 0.15; 0.70 0.72 0.76];
alph = [1 1 1 1 1 0.12 1 1];
views = {[-35 22], [0 90], [90 0], [150 24], [150 24], [-30 -25]};
tags  = {'iso', 'top', 'side', 'nose', 'nose_inside', 'belly'};
for k = 1:numel(views)
    fig = figure('Visible', 'off', 'Color', 'w', 'Position', [0 0 1100 900]);
    hold on;
    show = 1:8;
    if contains(tags{k}, 'inside'), show = [1:7]; end %#ok<NBRAK>
    if ~any(strcmp(tags{k}, {'iso', 'top'})), show = setdiff(show, 6); end
    for c = show
        idx = C == c;
        fv = F(idx,:);
        if contains(tags{k}, 'inside') && c == 1
            cen = (V(fv(:,1),:) + V(fv(:,2),:) + V(fv(:,3),:)) / 3;
            fv = fv(cen(:,1) < 0 | cen(:,3) < -P.bay + 2 | hypot(cen(:,1), cen(:,2)) > 75, :);   % cut away the right wall
        end
        patch('Vertices', V, 'Faces', fv, 'FaceColor', cols8(c,:), 'EdgeColor', 'none', 'FaceAlpha', alph(c));
    end
    axis equal off; view(views{k});
    if ~any(strcmp(tags{k}, {'iso', 'top'})), xlim([-140 140]); ylim([-140 140]); zlim([-50 50]); end
    camlight headlight; lighting gouraud; material dull;
    title(sprintf('RLDrone frame rev G  |  %d mm motor diagonal  |  %s', 2*P.R_motor, tags{k}));
    exportgraphics(fig, ['render_' tags{k} '.png'], 'Resolution', 110);
    close(fig);
end
end
