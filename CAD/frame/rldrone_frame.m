% RLDrone simple frame: parametric generator, rev C (wide fuselage).
% Rev C widens the plates to 110 x 146 so the ESP32 and nRF24 ride between the
% plates. Arm and leg bolt positions are unchanged, so rev B arms and legs fit.
%
% Every part prints flat with no supports. A part is a set of closed shells
% that only touch each other (never overlap), so any slicer reads it as one
% solid. Shells are either 2D profiles extruded along z (plates, root block,
% motor pad) or lofts through cross-sections (tapered arm beam, leg blade).
%
% Run:  cd to this folder, then  rldrone_frame
% Out:  stl/*.stl (print parts + assembly preview), render_*.png, report.
%
% Units: mm. Frame axes: +x forward, +y left, +z up. X layout, arms on diagonals.

clear; close all;
P = params();

parts.bottom_plate = bottom_plate(P);
parts.top_plate    = top_plate(P);
parts.arm          = arm(P);
parts.leg          = leg(P);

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
fprintf('frame solid mass (100%% fill): %.0f g\n', total);

% Print 2 (rev C): the two wide plates + 2 spare arms. The rev B print_all
% job already supplies 4 arms and 4 legs, which fit rev C unchanged.
arms2 = {'arm', 0, [-12 26], 'origin'; 'arm', 180, [241 56], 'origin'};
print_layout(parts, [arms2; {'bottom_plate', 0, [64 155], 'center'; 'top_plate', 0, [181 155], 'center'}], ...
    'print2_plates_spare_arms.stl');

[Va, Fa, Ca] = assembly(P, parts);
stlwrite(triangulation(Fa, Va), fullfile('stl', 'assembly_preview.stl'), 'binary');
report(P);
render(Va, Fa, Ca, P);

% ---------------------------------------------------------------- parameters
function P = params()
P.R_motor   = 200;    % motor axis distance from center (400 mm diagonal)
P.prop_d    = 254;    % 10 inch prop
P.plate     = [110 146];  % center plates, x (fore-aft) by y (side to side)
P.plate_rc  = 12;     % plate corner radius (arm sockets)
P.sag       = [7 0];  % depth of the concave front/rear sides, left/right sides (straight)
P.chord     = 70;     % length of each concave side
P.fillet    = 4;      % blend radius where the concave sides meet the corners
P.cres      = [7 14 20]; % curved cutouts: inset from edge, outer inset, half-length
P.plate_t   = 3;      % plate thickness (both plates)
P.gap       = 20;     % space between plates = arm root height

P.root_r    = [34 70];% arm root block span along the arm (clamped between plates)
P.root_w    = 16;
P.beam_x    = [70 181];  % lofted beam: root end to pad edge
P.beam_mid  = 166;    % where the taper ends and the blend into the pad begins
P.beam_wh   = [16 20; 11 9; 14 4];  % [width height] at root, at beam_mid, at pad
P.sec_n     = 3;      % superellipse exponent of the beam crown (2 = ellipse)
P.pad_r     = 19;
P.pad_steps = [19 0 1.0; 19 1.0 3.2; 18.6 3.2 3.6; 17.9 3.6 4.0];  % [radius z0 z1], rounded top edge
P.pad_t     = 4;
% Included screws are M3x6 and the listing says the mount must be >= 3 mm,
% so a 1 mm counterbore under each slot leaves exactly 3 mm of pad to clamp.
P.mot_cbore = [6.4 1.0];   % counterbore slot width, depth (first pad layer only)

P.clamp_r   = [48 66];% clamp bolt positions along each arm (2 x M3 per arm)
P.m3        = 3.4;    % M3 clearance hole
P.m3_pilot  = 2.6;    % M3 self-tap pilot (ESC bosses)
P.m25_pilot = 2.2;    % M2.5 self-tap pilot (Pi posts)

% motor: HAWK'S WORK 2212 920KV (Amazon B0DNHQS931). Seller listings give
% 16 x 19 mm hole spacing, M3, body diameter 27.8 mm, height 38 mm, 52 g.
% Not a maker drawing, so the slots keep +/-0.4 mm of radial play.
P.mot_slot  = [7.6 9.9];
P.mot_slot_w= 3.3;
P.mot_center= 9;
P.motor     = [27.8 38];   % body diameter, height (placeholder for the preview)

P.esc_pat   = 30.5;   % SEQURE 4in1 per listing title; hole size unverified
P.esc_boss  = [7 4];  % boss diameter, height
P.center_hole = 22;   % bottom plate: ESC power leads down to the battery

P.pi_pat    = [58 49];% Pi 5 holes, official drawing (Raspberry Pi Ltd)
P.pi_post   = [6.5 12];
P.pi_board  = [85 56];

P.leg_h     = 46;     % battery 36.5 tall hangs under the bottom plate
P.leg_cap   = 3;      % solid top with M3 clearance holes
P.leg_bore  = 6.5;    % bolt-head / hex key access from below
P.leg_L     = 30;     % blade length along the arm
P.leg_W     = [12 10];% blade width at top, at bottom (before the foot)
P.foot      = [5 6 2.2];  % foot flare: extra length, extra width, decay height

% Boards on the bottom plate, between the plates (sizes are seller listings).
% size = [x y] footprint as mounted; win = window [x0 x1 y0 y1] relative to the
% board center for pins that must hang through the plate.
B.esp  = struct('size', [52 29], 'c', [0 55], ...      % AITRIP ESP32 devkit, 30-pin, pins down
                'win', [-22 22 -15 15]);               % both pin rows + jumper housings; rests on its ends
B.nrf  = struct('size', [15.5 41], 'c', [0 -50.5], ... % HiLetgo nRF24 PA/LNA along y, SMA out the side
                'win', [-5 5 9 20]);                   % 2x4 header at the inner end
B.ubec = [43 21 8];   % SoloGood UBEC: top plate under the Pi, beside the IMU (preview only)
B.clr   = 0.5;        % clearance around each board
B.lip   = 2;          % corner post wall
B.post  = 6;          % corner post leg length
P.boards = B;

P.batt      = [70 35.5 36.5];   % Zeee 4S 1500 per listing (preview only)
P.strap_y   = 21;
P.strap     = [24 3.5];

P.rho       = 1.27;   % PETG g/cm^3 (typical datasheet value)
P.n         = 64;     % small circle segments
P.qty = struct('bottom_plate', 1, 'top_plate', 1, 'arm', 4, 'leg', 4);
end

% -------------------------------------------------------------------- parts
function S = bottom_plate(P)
base = plate_outline(P);
holes = [clamp_holes(P), ...
         slot([-P.strap(1)/2  P.strap_y], [P.strap(1)/2  P.strap_y], P.strap(2)), ...
         slot([-P.strap(1)/2 -P.strap_y], [P.strap(1)/2 -P.strap_y], P.strap(2)), ...
         circ([0 0], P.center_hole/2, 96), ...
         crescents(P, [0 180])];           % front and rear only
B = P.boards; posts = polyshape();
for b = [B.esp B.nrf]
    w = b.win;
    holes = [holes, rrect(b.c + [mean(w(1:2)) mean(w(3:4))], [diff(w(1:2)) diff(w(3:4))], 2)]; %#ok<AGROW>
    posts = union(posts, corner_posts(b.c, b.size, B));
end
posts = intersect(subtract(posts, arm_keepout(P, 0.5)), base);   % never under an arm root or beam
S = shell_layer(subtract(base, union(holes)), [0 P.plate_t]);
h = P.esc_pat / 2;
c = [h h; -h h; -h -h; h -h];
boss = polyshape(); pil = polyshape();
for k = 1:4
    boss = union(boss, circ(c(k,:), P.esc_boss(1)/2, P.n));
    pil  = union(pil,  circ(c(k,:), P.m3_pilot/2, P.n));
end
S = [S, shell_layer(union(subtract(boss, pil), posts), [P.plate_t P.plate_t + P.esc_boss(2)])];
end

function p = corner_posts(c, sz, B)
% L-shaped posts at the four corners of a board footprint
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

function S = top_plate(P)
base = plate_outline(P);
px = P.pi_pat(1)/2; py = P.pi_pat(2)/2;
pc = [px py; -px py; -px -py; px -py];
pil = polyshape();
for k = 1:4, pil = union(pil, circ(pc(k,:), P.m25_pilot/2, P.n)); end
holes = [clamp_holes(P), pil, crescents(P, [0 90 180 270]), ...
         slot([14 0], [26 0], 7)];        % IMU / ESC harness down to the lower deck
S = shell_layer(subtract(base, union(holes)), [0 P.plate_t]);
post = polyshape();
for k = 1:4, post = union(post, circ(pc(k,:), P.pi_post(1)/2, P.n)); end
S = [S, shell_layer(subtract(post, pil), [P.plate_t P.plate_t + P.pi_post(2)])];
end

function S = arm(P)
% built along +x, x = distance from frame center
root = polyshape(P.root_r([1 2 2 1]), P.root_w/2 * [-1 -1 1 1]);
clamp = union(circ([P.clamp_r(1) 0], P.m3/2, P.n), circ([P.clamp_r(2) 0], P.m3/2, P.n));
S = shell_layer(subtract(root, clamp), [0 P.gap]);

% tapered beam: lofted D-sections, flat bottom on the bed, rounded crown
xs = linspace(P.beam_x(1), P.beam_x(2), 112);
S = [S, loft_x(xs, @(x) dsection(beam_wh(P, x), P.sec_n))];

% motor pad with a stepped round-over; the strip meets the beam end face exactly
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
    if P.pad_steps(k, 3) <= P.mot_cbore(2), cut = cb; end   % screw-head pocket on the underside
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

function S = leg(P)
% tapered blade around two straight bores, flared foot, solid cap with M3 holes
d  = diff(P.clamp_r) / 2;
zt = P.leg_h - P.leg_cap;
zs = unique([0:0.4:6, 6:2.5:zt, zt]);
N = 72; nb = 40;
K = numel(zs);
V = zeros(0, 3); F = zeros(0, 3);
rings = cell(K, 1);
for i = 1:K
    rings{i} = stadium(leg_L(P, zs(i)), leg_W(P, zs(i), zt), N);
    V = [V; rings{i} repmat(zs(i), N, 1)]; %#ok<AGROW>
end
j0 = (1:N)'; j1 = circshift(j0, -1);
for i = 1:K-1
    a = (i-1)*N; b = i*N;
    F = [F; a+j0 a+j1 b+j1; a+j0 b+j1 b+j0]; %#ok<AGROW>
end
% bores (clockwise rings, faces point into the bore)
bores = {ring_circle([-d 0], P.leg_bore/2, nb, true), ring_circle([d 0], P.leg_bore/2, nb, true)};
bidx = cell(2, 2);
for k = 1:2
    base = size(V, 1);
    V = [V; bores{k} zeros(nb, 1); bores{k} repmat(zt, nb, 1)]; %#ok<AGROW>
    i0 = (1:nb)'; i1 = circshift(i0, -1);
    F = [F; base + [i0 i1 i1 + nb]; base + [i0 i1 + nb i0 + nb]]; %#ok<AGROW>
    bidx{k, 1} = base + i0; bidx{k, 2} = base + nb + i0;
end
% caps: annulus with two holes, constrained triangulation on the exact ring vertices
F = [F; cap(V, {(1:N)', bidx{1,1}, bidx{2,1}}, -1)];
F = [F; cap(V, {(K-1)*N + (1:N)', bidx{1,2}, bidx{2,2}}, +1)];
S = shell(V, F);
top = polyshape(rings{end}(:,1), rings{end}(:,2));
m3 = union(circ([-d 0], P.m3/2, P.n), circ([d 0], P.m3/2, P.n));
S = [S, shell_layer(subtract(top, m3), [zt P.leg_h])];
end

function L = leg_L(P, z)
L = P.leg_L + P.foot(1) * exp(-z / P.foot(3));
end

function W = leg_W(P, z, zt)
W = P.leg_W(2) + (P.leg_W(1) - P.leg_W(2)) * (z / zt)^1.6 + P.foot(2) * exp(-z / P.foot(3));
end

% ---------------------------------------------------------------- 2D helpers
function [half, sag] = side_of(P, a)
% half-width and sag of the plate side whose outward normal is at angle a
k = 1 + mod(round(a / 90), 2);   % 0/180 -> x sides, 90/270 -> y sides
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
p = polybuffer(polybuffer(p, r, 'JointType', 'round'), -r, 'JointType', 'round');   % blend concave joins
p = polybuffer(polybuffer(p, -r, 'JointType', 'round'), r, 'JointType', 'round');   % keep convex corners round
end

function H = crescents(P, angles)
% cutouts that follow each side: curved on concave sides, straight on flat ones
H = polyshape();
for a = angles
    [half, sag] = side_of(P, a);
    u = [cosd(a) sind(a)]; t = [-u(2) u(1)];
    L = P.cres(3);
    box = polyshape([u*10 + t*L; u*10 - t*L; u*half - t*L; u*half + t*L]);
    if sag > 0
        Rc = (P.chord^2 / 4 + sag^2) / (2 * sag);
        c = u * (half + Rc - sag);
        band = subtract(circ(c, Rc + P.cres(2), 1440), circ(c, Rc + P.cres(1), 1440));
    else
        band = polyshape([u*(half - P.cres(1)) + t*2*L; u*(half - P.cres(1)) - t*2*L; ...
                          u*(half - P.cres(2)) - t*2*L; u*(half - P.cres(2)) + t*2*L]);
    end
    cut = intersect(band, box);
    w = (P.cres(2) - P.cres(1)) / 2 - 0.5;
    cut = polybuffer(polybuffer(cut, -w, 'JointType', 'round'), w, 'JointType', 'round');
    H = union(H, cut);
end
end

function K = arm_keepout(P, margin)
% plan footprint of the arm roots and beams between the plates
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

function p = circ(c, r, n)
t = (0:n-1)' * 2*pi/n;
p = polyshape(c(1) + r*cos(t), c(2) + r*sin(t));
end

function xy = ring_circle(c, r, n, cw)
t = (0:n-1)' * 2*pi/n;
if cw, t = -t; end
xy = [c(1) + r*cos(t), c(2) + r*sin(t)];
end

function xy = stadium(L, W, N)
% CCW stadium ring, N points, ends are semicircles of radius W/2
r = W/2; c = L/2 - r; h = N/2;
t1 = linspace(-pi/2, pi/2, h)'; t2 = linspace(pi/2, 3*pi/2, h)';
xy = [c + r*cos(t1), r*sin(t1); -c + r*cos(t2), r*sin(t2)];
end

function yz = dsection(wh, n)
% CCW in (y, z): superellipse crown from right to left, then flat bottom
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
% closed loft along x through convex (y,z) sections, all CCW with the same point count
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

function T = cap(V, loops, sgn)
% triangulate a planar face bounded by the given vertex loops (outer first)
idx = vertcat(loops{:});
P2 = V(idx, 1:2);
C = zeros(0, 2); off = 0;
for k = 1:numel(loops)
    n = numel(loops{k}); i0 = (1:n)'; C = [C; off + [i0 circshift(i0, -1)]]; off = off + n; %#ok<AGROW>
end
DT = delaunayTriangulation(P2, C);
assert(size(DT.Points, 1) == size(P2, 1), 'cap triangulation added points');
T = DT.ConnectivityList(isInterior(DT), :);
a = P2(T(:,2),:) - P2(T(:,1),:); b = P2(T(:,3),:) - P2(T(:,1),:);
flip = sign(a(:,1).*b(:,2) - a(:,2).*b(:,1)) ~= sgn;
T(flip, :) = T(flip, [1 3 2]);
T = idx(T);
if size(T, 2) ~= 3, T = reshape(T, [], 3); end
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
% Parts on one 256 x 256 Bambu bed (front-left 18 x 28 corner kept empty).
% Bed coordinates, origin front-left. Each row: {part, rotation deg, xy, mode};
% mode 'origin' moves the part's own origin to xy, 'center' centers its bbox there.
% Arms alternate direction so each pad nests beside the next arm's root, 3 mm apart.
% Exported as one STL so the slicer keeps the layout.
V = zeros(0, 3); F = zeros(0, 3); boxes = zeros(0, 4);
for i = 1:size(L, 1)
    [v, f] = merge(parts.(L{i,1}));
    a = L{i,2};
    R = [cosd(a) -sind(a) 0; sind(a) cosd(a) 0; 0 0 1];
    v = v * R';
    if strcmp(L{i,4}, 'center'), v(:,1:2) = v(:,1:2) - (min(v(:,1:2)) + max(v(:,1:2))) / 2; end
    v = v + [L{i,3} 0];
    boxes(end+1, :) = [min(v(:,1:2)) max(v(:,1:2))]; %#ok<AGROW>
    F = [F; f + size(V, 1)]; V = [V; v]; %#ok<AGROW>
end
lo = min(V(:,1:2)); hi = max(V(:,1:2));
assert(all(lo >= 3) && all(hi <= 253), 'layout leaves the 256 mm bed');
assert(~any(boxes(:,1) < 18 & boxes(:,2) < 28), 'part in the front-left exclusion corner');
stlwrite(triangulation(F, V), fullfile('stl', fname), 'binary');
fprintf('%s: %d parts, footprint x %.0f..%.0f, y %.0f..%.0f mm\n', fname, size(L, 1), lo(1), hi(1), lo(2), hi(2));
end

% ------------------------------------------------------------------ assembly
function [V, F, C] = assembly(P, parts)
% colors: 1 printed, 2 motor (placeholder), 3 battery, 4 Pi, 5 boards, 6 prop disc
V = zeros(0,3); F = zeros(0,3); C = zeros(0,1);
    function add(v, f, c)
        F = [F; f + size(V,1)]; V = [V; v]; C = [C; repmat(c, size(f,1), 1)];
    end
t = P.plate_t;
[v, f] = merge(parts.bottom_plate); add(v + [0 0 -t], f, 1);
[v, f] = merge(parts.top_plate);    add(v + [0 0 P.gap], f, 1);
[va, fa] = merge(parts.arm);
[vl, fl] = merge(parts.leg);
vl(:,1) = vl(:,1) + mean(P.clamp_r); vl(:,3) = vl(:,3) - P.leg_h - t;
for ang = 45:90:315
    R = [cosd(ang) -sind(ang) 0; sind(ang) cosd(ang) 0; 0 0 1];
    add(va * R', fa, 1);
    add(vl * R', fl, 1);
    mc = P.R_motor * [cosd(ang) sind(ang)];
    [v, f] = prism(circ(mc, P.motor(1)/2, P.n), [P.pad_t P.pad_t + P.motor(2)]);   % listing size
    add(v, f, 2);
    [v, f] = prism(circ(mc, P.prop_d/2, 96), [P.pad_t + P.motor(2) - 4, P.pad_t + P.motor(2) - 3.7]);
    add(v, f, 6);
end
[v, f] = prism(rrect([0 0], P.batt([1 2]), 2), [-t - P.batt(3) -t]); add(v, f, 3);
[v, f] = prism(rrect([0 0], [36 36], 2), [P.esc_boss(2) P.esc_boss(2) + 6]); add(v, f, 5);
% boards on the bottom plate between the plates (listing sizes, ~5 mm tall above the PCB)
B = P.boards;
for b = [B.esp B.nrf]
    [v, f] = prism(rrect(b.c, b.size, 1), [1 7]); add(v, f, 5);
end
% UBEC on the top plate under the Pi, beside the IMU
[v, f] = prism(rrect([0 -21], B.ubec([1 2]), 2), [P.gap + t, P.gap + t + B.ubec(3)]); add(v, f, 5);
pz = P.gap + t + P.pi_post(2);
[v, f] = prism(rrect([0 0], P.pi_board, 3), [pz pz + 1.6]); add(v, f, 4);
end

function report(P)
adj = sqrt(2) * P.R_motor;
fprintf('\nadjacent motor spacing %.1f mm, prop tip gap %.1f mm\n', adj, adj - P.prop_d);
fprintf('prop disc reaches %.1f mm from center; Pi corner at %.1f mm\n', ...
    P.R_motor - P.prop_d/2, hypot(P.pi_board(1)/2, P.pi_board(2)/2));
for x = [P.beam_x(1) 120 P.beam_mid P.beam_x(2)]
    wh = beam_wh(P, x);
    fprintf('arm section at r = %5.1f: %4.1f wide x %4.1f tall\n', x, wh);
end
fprintf('beam meets pad %.1f mm from motor axis; bell radius %.1f (listing) -> %.1f mm clearance\n', ...
    P.R_motor - P.beam_x(2), P.motor(1)/2, P.R_motor - P.beam_x(2) - P.motor(1)/2);
fprintf('motor screw grip under counterbore %.1f mm (M3x6 included -> %.1f mm into motor)\n', ...
    P.pad_t - P.mot_cbore(2), 6 - (P.pad_t - P.mot_cbore(2)));
zt = P.leg_h - P.leg_cap;
fprintf('leg blade: %.1f wide at top, %.1f at mid-height, min wall beside bore %.2f mm\n', ...
    leg_W(P, zt, zt), leg_W(P, zt/2, zt), leg_W(P, 8, zt)/2 - P.leg_bore/2);
fprintf('clamp bolt grip %.1f mm -> M3 x 35 with nylock nut\n', P.leg_cap + 2*P.plate_t + P.gap);
fprintf('ground clearance under battery %.1f mm\n', P.leg_h - P.batt(3));
% boards between the plates: clear of every arm root and beam, inside the plate
B = P.boards; K = arm_keepout(P, 0); base = plate_outline(P);
for nm = {'esp', 'nrf'}
    b = B.(nm{1});
    fp = rrect(b.c, b.size + 2*B.clr, 0.5);
    assert(area(intersect(fp, K)) < 1e-6, '%s board footprint hits an arm', nm{1});
    gapArm = min(arrayfun(@(a) min(abs(-sind(a)*fp.Vertices(:,1) + cosd(a)*fp.Vertices(:,2))), 45:90:315)) - P.root_w/2;
    edge = P.plate(2)/2 - max(abs(fp.Vertices(:,2)));
    fprintf('%s board %gx%g at (%g,%g): %.1f mm from nearest arm, %.1f mm from plate edge\n', ...
        nm{1}, b.size, b.c, gapArm, edge);
end
assert(area(subtract(rrect(B.esp.c, B.esp.size, 0.5), base)) < 1e-6, 'ESP32 overhangs the plate');
fprintf('arm clamp holes unchanged at r = %g and %g mm -> rev B arms and legs bolt on\n', P.clamp_r);
end

function render(V, F, C, P)
cols = [0.80 0.82 0.85; 0.25 0.25 0.28; 0.95 0.75 0.20; 0.10 0.55 0.25; 0.20 0.35 0.75; 0.6 0.7 0.9];
views = {[-35 25], [0 90], [-20 8]}; tags = {'iso', 'top', 'low'};
for k = 1:numel(views)
    fig = figure('Visible', 'off', 'Color', 'w', 'Position', [0 0 1100 900]);
    hold on;
    for c = 1:6
        idx = C == c;
        a = 1; if c == 6, a = 0.12; end
        patch('Vertices', V, 'Faces', F(idx,:), 'FaceColor', cols(c,:), 'EdgeColor', 'none', 'FaceAlpha', a);
    end
    axis equal off; view(views{k}); camlight headlight; lighting gouraud; material dull;
    title(sprintf('RLDrone frame rev C  |  %d mm motor diagonal  |  %s', 2*P.R_motor, tags{k}));
    exportgraphics(fig, ['render_' tags{k} '.png'], 'Resolution', 110);
    close(fig);
end
end
