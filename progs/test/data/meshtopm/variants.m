# A 3x3 grid with sparse, out-of-order ids, comments between elements, normals, and a sharp edge.
Vertex 90  2 2 0
Vertex 10  0 0 0
Vertex 20  1 0 0
Vertex 30  2 0 0 {normal=(0 0 1)}
# A comment among the vertices.
Vertex 40  0 1 0
Vertex 50  1 1 0.2
Vertex 60  2 1 0
Vertex 70  0 2 0
Vertex 80  1 2 0
Face 7  50 60 90
Face 1  10 20 50
Face 2  10 50 40
Face 3  20 30 60
Face 4  20 60 50
Face 5  40 50 80
Face 6  40 80 70
# A comment among the faces.
Face 8  50 90 80
Corner 50 1 {normal=(0 -0.3 1)}
Corner 50 2 {normal=(0 -0.3 1)}
Corner 50 4 {normal=(0 -0.3 1)}
Corner 50 5 {normal=(0 0.3 1)}
Corner 50 7 {normal=(0 0.3 1)}
Corner 50 8 {normal=(0 0.3 1)}
Edge 40 50 {sharp}
Edge 50 60 {sharp}
