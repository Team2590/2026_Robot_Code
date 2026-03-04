package frc.robot.util;

import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.Waypoint;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import java.awt.geom.AffineTransform;
import java.awt.geom.Path2D;
import java.awt.geom.PathIterator;
import java.awt.geom.Point2D;
import java.awt.geom.Rectangle2D;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import org.json.simple.parser.ParseException;

public class FRCPolygon {

  private final Path2D.Double path;
  private final String name;

  public FRCPolygon(String polygonName, Translation2d... translations) {
    path = new Path2D.Double();
    this.name = polygonName;
    if (translations.length > 0) {
      path.moveTo(translations[0].getX(), translations[0].getY());
      for (int i = 1; i < translations.length; i++) {
        path.lineTo(translations[i].getX(), translations[i].getY());
      }
      path.closePath();
    }
  }

  public FRCPolygon(String polygonName, Path2D path) {
    this.path = new Path2D.Double(path);
    this.name = polygonName;
  }

  public FRCPolygon(String polygonName, String pathPlannername) {
    PathPlannerPath ppath = null;
    try {
      ppath = PathPlannerPath.fromPathFile(pathPlannername);
    } catch (IOException e) {
      // System.out.println("Error reading File:" + e);
    } catch (ParseException e) {
      // System.out.println("Error Parsing File" + e);
    }

    List<Translation2d> translations = new ArrayList<>();
    for (Waypoint w : ppath.getWaypoints()) {
      translations.add(w.anchor());
    }
    this.path = new Path2D.Double();
    this.name = polygonName;
    if (translations.size() > 0) {
      this.path.moveTo(translations.get(0).getX(), translations.get(0).getY());
      for (int i = 1; i < translations.size(); i++) {
        this.path.lineTo(translations.get(i).getX(), translations.get(i).getY());
      }
      this.path.closePath();
    }
  }

  public FRCPolygon(String polygonName, FRCPolygon frcPolygon) {
    this.path = new Path2D.Double(frcPolygon.path);
    this.name = polygonName;
  }

  public FRCPolygon(String polygonName, List<Translation2d[]> polygons) {
    path = new Path2D.Double();
    this.name = polygonName;
    for (Translation2d[] translations : polygons) {
      if (translations.length > 0) {
        path.moveTo(translations[0].getX(), translations[0].getY());
        for (int i = 1; i < translations.length; i++) {
          path.lineTo(translations[i].getX(), translations[i].getY());
        }
        path.closePath();
      }
    }
  }

  public Pose2d[] getVertices() {
    List<Pose2d> vertices = new ArrayList<>();
    PathIterator pathIterator = path.getPathIterator(null);
    double[] coords = new double[6];
    Translation2d firstPoint = null;
    while (!pathIterator.isDone()) {
      int type = pathIterator.currentSegment(coords);
      if (type == PathIterator.SEG_MOVETO) {
        if (firstPoint != null) {
          vertices.add(new Pose2d(firstPoint.getX(), firstPoint.getY(), new Rotation2d()));
          // vertices.add(null); // AdvantageScope trajectory doesn't support null, so we just link
        }
        firstPoint = new Translation2d(coords[0], coords[1]);
        vertices.add(new Pose2d(coords[0], coords[1], new Rotation2d()));
      } else if (type == PathIterator.SEG_LINETO) {
        vertices.add(new Pose2d(coords[0], coords[1], new Rotation2d()));
      } else if (type == PathIterator.SEG_CLOSE) {
        if (firstPoint != null) {
          vertices.add(new Pose2d(firstPoint.getX(), firstPoint.getY(), new Rotation2d()));
        }
      }
      pathIterator.next();
    }
    return vertices.toArray(new Pose2d[0]);
  }

  public void translate(double x, double y) {
    AffineTransform at = AffineTransform.getTranslateInstance(x, y);
    path.transform(at);
  }

  public void flipSide(boolean blueside) {

    if (!blueside) {
      AffineTransform at = AffineTransform.getQuadrantRotateInstance(2, 8.756, 4);
      path.transform(at);
    }
  }

  public void translate(Translation2d translation) {
    translate(translation.getX(), translation.getY());
  }

  public void rotate(double theta) {
    Rectangle2D bounds = path.getBounds2D();
    double centerX = bounds.getCenterX();
    double centerY = bounds.getCenterY();
    AffineTransform at = AffineTransform.getRotateInstance(theta, centerX, centerY);
    path.transform(at);
  }

  public void transform(AffineTransform at) {
    path.transform(at);
  }

  public void scale(double scaleFactor) {
    AffineTransform at = AffineTransform.getScaleInstance(scaleFactor, scaleFactor);
    path.transform(at);
  }

  public void scale(double xScaleFactor, double yScaleFactor) {
    AffineTransform at = AffineTransform.getScaleInstance(xScaleFactor, yScaleFactor);
    path.transform(at);
  }

  public Rectangle2D getBounds2D() {
    return path.getBounds2D();
  }

  public boolean contains(double x, double y) {
    return path.contains(x, y);
  }

  public boolean contains(Point2D p) {
    return path.contains(p);
  }

  public boolean contains(double x, double y, double w, double h) {
    return path.contains(x, y, w, h);
  }

  public boolean contains(Rectangle2D r) {
    return path.contains(r);
  }

  public boolean intersects(double x, double y, double w, double h) {
    return path.intersects(x, y, w, h);
  }

  public boolean intersects(Rectangle2D r) {
    return path.intersects(r);
  }

  public Path2D.Double getPath() {
    return path;
  }

  public Rectangle2D getBoundingRect() {
    return path.getBounds2D();
  }

  public boolean contains(Translation2d translation) {
    return contains(translation.getX(), translation.getY());
  }

  public String getName() {
    return name;
  }
}