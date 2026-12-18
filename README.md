The two files are C++ implementations of both DFS AND BFS algorthims
i also added at the end a mode of comparion on what is printed to console
You may however note the use of some advanced c++ concepts like inline code and static assert . i simply took the opportunity to learn some more advanced stuff for the assignment
as a constraint i also avoided using standard c++ libraries as most of them would have simplified the implementaiton so i limited to unistd.h which only has modes to write to console and basic stuff

the two also reuse each others code at most and they differ in the following
DFS has its own different FixedStack since the searching is more like a Last in First out
while BFS uses a Queue 
both were implemented as classes to simplify
both codes also have ways to construct a graph to simplify how to use it and most of the complexities are abstracted away at the end
I may have overdone this but it was an opportunity to practice some stuff 
