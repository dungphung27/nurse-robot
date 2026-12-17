
import cv2
import numpy as np

class PlaneCompletion:

    def __init__(self):
        self.points = []
        self.window = "Leap Plane Completion"
        self.initialized = False
        self.rng = np.random.default_rng(42)

    def mouse_callback(self, event, x, y, flags, param):

        # Click 4 dinh cua mat phang
        if event == cv2.EVENT_LBUTTONDOWN:
            if len(self.points) < 4:
                self.points.append((x, y))

        # Click chuot phai de reset
        elif event == cv2.EVENT_RBUTTONDOWN:
            self.points.clear()

    def complete(self, image, depth, P1, map_valid,
                 min_depth=0.12, max_depth=0.60):

        completed = depth.copy()
        added = np.zeros(depth.shape, dtype=bool)

        if len(self.points) != 4:
            return completed, added

        fx = float(P1[0, 0])
        fy = float(P1[1, 1])
        cx = float(P1[0, 2])
        cy = float(P1[1, 2])

        # Mask mat phang duoc chon
        polygon = cv2.convexHull(
            np.array(self.points, dtype=np.int32)
        )

        mask = np.zeros(depth.shape, dtype=np.uint8)
        cv2.fillConvexPoly(mask, polygon, 1)

        roi = mask.astype(bool) & map_valid

        # Chi su dung depth dang tin cay
        measured = (
            roi
            & np.isfinite(depth)
            & (depth >= min_depth)
            & (depth <= max_depth)
        )

        v, u = np.where(measured)

        if len(u) < 50:
            return completed, added

        # Gioi han diem dung cho RANSAC
        if len(u) > 1500:
            idx = self.rng.choice(
                len(u), 1500, replace=False
            )
            u, v = u[idx], v[idx]

        z = depth[v, u].astype(np.float64)

        # Mo hinh inverse depth cua mat phang:
        # 1/Z = a*x + b*y + c
        A = np.column_stack((
            (u - cx) / fx,
            (v - cy) / fy,
            np.ones(len(u))
        ))

        target = 1.0 / z

        best = None
        best_count = 0

        # RANSAC
        for _ in range(60):

            idx = self.rng.choice(
                len(u), 3, replace=False
            )

            try:
                coef = np.linalg.solve(
                    A[idx], target[idx]
                )
            except np.linalg.LinAlgError:
                continue

            inv_z = A @ coef

            with np.errstate(
                divide="ignore", invalid="ignore"
            ):
                pred = 1.0 / inv_z

            # Sai so depth toi da 10 mm
            inliers = (
                np.isfinite(pred)
                & (pred > 0)
                & (np.abs(pred - z) < 0.010)
            )

            count = int(inliers.sum())

            if count > best_count:
                best_count = count
                best = inliers

        # Yeu cau it nhat 75% diem dong thuan
        if best is None:
            return completed, added

        if best_count / len(u) < 0.75:
            return completed, added

        # Fit lai mat phang tu cac inlier
        coef, _, rank, _ = np.linalg.lstsq(
            A[best],
            target[best],
            rcond=None
        )

        if rank < 3:
            return completed, added

        # Khong ngoai suy ra ngoai vung
        # duoc bao quanh boi cac diem inlier
        pixels = np.column_stack((
            u[best], v[best]
        )).astype(np.int32)

        hull = cv2.convexHull(pixels)

        if cv2.contourArea(hull) < 0.5 * roi.sum():
            return completed, added

        support = np.zeros(
            depth.shape, dtype=np.uint8
        )

        cv2.fillConvexPoly(support, hull, 1)

        # Chi khoi phuc pixel bi mat depth
        missing = (
            roi
            & support.astype(bool)
            & ~np.isfinite(depth)
        )

        vv, uu = np.where(missing)

        inverse_depth = (
            coef[0] * (uu - cx) / fx
            + coef[1] * (vv - cy) / fy
            + coef[2]
        )

        with np.errstate(
            divide="ignore", invalid="ignore"
        ):
            predicted = 1.0 / inverse_depth

        valid = (
            np.isfinite(predicted)
            & (predicted >= min_depth)
            & (predicted <= max_depth)
        )

        completed[vv[valid], uu[valid]] = (
            predicted[valid]
        )

        added[vv[valid], uu[valid]] = True

        return completed, added

    def update(self, image, depth, P1, map_valid,
               min_depth=0.12, max_depth=0.60):

        if not self.initialized:

            cv2.namedWindow(self.window)

            cv2.setMouseCallback(
                self.window,
                self.mouse_callback
            )

            self.initialized = True

        completed, added = self.complete(
            image, depth, P1, map_valid,
            min_depth, max_depth
        )

        preview = cv2.cvtColor(
            image, cv2.COLOR_GRAY2BGR
        )

        # Xanh la: depth do duoc
        preview[np.isfinite(depth)] = (0, 200, 0)

        # Cam: depth khoi phuc
        preview[added] = (0, 165, 255)

        for p in self.points:
            cv2.circle(preview, p, 4, (255, 255, 255), -1)

        if len(self.points) == 4:

            polygon = cv2.convexHull(
                np.array(self.points, dtype=np.int32)
            )

            cv2.polylines(
                preview, [polygon], True,
                (255, 255, 255), 1
            )

            center = np.mean(polygon.reshape(-1, 2),
                             axis=0).astype(int)

            x, y = center

            z = completed[y, x]

            if np.isfinite(z):

                label = (
                    "estimated"
                    if added[y, x]
                    else "stereo"
                )

                msg = f"Center Z: {z*100:.1f} cm ({label})"

                cv2.circle(
                    preview, (x, y), 4,
                    (255, 0, 255), -1
                )

            else:
                msg = "Center: invalid"

            cv2.putText(
                preview, msg, (10, 20),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5, (255, 255, 255), 1
            )

        cv2.putText(
            preview,
            f"Added: {added.sum()} pixels",
            (10, 40),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5, (0, 165, 255), 1
        )

        cv2.imshow(self.window, preview)

        return completed, added
